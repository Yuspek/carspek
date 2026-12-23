#include "../include/AdasController.hpp"
#include "../include/Logger.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

/**
 * ============================================================================
 * GÖREVLİ EKİP ÜYESİ: 2. Karar Algoritmacısı (Core Engine)
 * ============================================================================
 */

AdasController::AdasController(IVehiclePlatform &platform)
    : m_platform(platform) {}

void AdasController::processLogic(double dt_seconds) {
    if (std::isfinite(dt_seconds) && dt_seconds > 0.001 && dt_seconds <= 1.0) {
        m_lastDt = dt_seconds;
    }

    // 1. Sensör soyutlama katmanından telemetri verisini oku
    TelemetryData telemetry = m_platform.getData();

    // 2. Saf karar motorunu çalıştır ve eyleyici (aktüatör) komutunu üret
    ActuatorCommand command = evaluate(telemetry);

    // 3. Üretilen aktüatör komutunu donanım/simülasyon katmanına ilet
    m_platform.applyActuatorCommand(command);
}

void AdasController::reset() {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_state = AdasDecisionState{};
    m_lastCommand = ActuatorCommand{};
    m_prevRadarDistance = -1.0;
    m_prevAccMode = "Kapali";
    m_accSpeedPid.reset();
    m_accDistancePid.reset();
}

ActuatorCommand AdasController::evaluate(const TelemetryData &telemetry) {
    // Bozuk (NaN / Inf) sensör girdilerine karşı koruma
    TelemetryData safeTelemetry = telemetry;
    if (!std::isfinite(safeTelemetry.speed_kmh) || safeTelemetry.speed_kmh < 0.0) {
        safeTelemetry.speed_kmh = 0.0;
    }
    if (!std::isfinite(safeTelemetry.radar_distance)) {
        safeTelemetry.radar_distance = 99.0;
    }
    if (!std::isfinite(safeTelemetry.lead_car_speed_kmh) || safeTelemetry.lead_car_speed_kmh < 0.0) {
        safeTelemetry.lead_car_speed_kmh = 0.0;
    }
    if (!std::isfinite(safeTelemetry.obstacle_distance) || safeTelemetry.obstacle_distance < 0.0) {
        safeTelemetry.obstacle_distance = 100.0;
    }
    if (!std::isfinite(safeTelemetry.lane_offset)) {
        safeTelemetry.lane_offset = 0.0;
    }

    AdasDecisionState nextState;
    ActuatorCommand cmd;

    // Alt karar algoritmalarını sırasıyla çalıştır
    processFollowingAndCutIn(safeTelemetry, nextState);
    processAEB(safeTelemetry, nextState, cmd);
    processACC(safeTelemetry, nextState, cmd);
    processSuspension(safeTelemetry, nextState, cmd);
    processTSR(safeTelemetry, nextState);
    processLDW(safeTelemetry, nextState);

    AdasDecisionState prevState;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        prevState = m_state;
        m_state = nextState;
        m_lastCommand = cmd;
    }

    // Yalnızca durum değişimlerinde log üret (20 Hz log taşmasını önler)
    logStateTransitions(prevState, nextState, safeTelemetry);

    return cmd;
}

void AdasController::processFollowingAndCutIn(const TelemetryData &telemetry,
                                              AdasDecisionState &nextState) {
    // 1. Öndeki aracın hızını radar mesafe değişiminden (Range-Rate + Doppler) hesapla
    double estimatedLeadSpeed = telemetry.lead_car_speed_kmh;
    if (m_prevRadarDistance > 0.0 && m_lastDt > 0.001) {
        double deltaDist = telemetry.radar_distance - m_prevRadarDistance;
        // Hedef sıçraması (yeni araç / cut-in) yoksa mesafe türevinden hızı hesapla
        if (std::abs(deltaDist) < 2.5) {
            double relVel_ms = deltaDist / m_lastDt; // + ise uzaklaşıyor, - ise yaklaşıyor
            double egoVel_ms = telemetry.speed_kmh / 3.6;
            double rawLead_kmh = std::max(0.0, (egoVel_ms + relVel_ms) * 3.6);
            // Sensör füzyonu ile gürültüsüz hız değeri
            estimatedLeadSpeed = 0.65 * rawLead_kmh + 0.35 * telemetry.lead_car_speed_kmh;
        }
    }
    m_prevRadarDistance = telemetry.radar_distance;
    nextState.calculated_lead_speed_kmh = estimatedLeadSpeed;

    // 2. Yan şeritten önümüze araç çıkma (Cut-in) algılaması
    double lateralGap = std::abs(telemetry.lead_lateral_pos - telemetry.ego_lateral_pos);
    bool enteringOurPath = telemetry.lead_in_ego_lane || (telemetry.cut_in_active && lateralGap <= 1.15);
    bool targetAhead = enteringOurPath && telemetry.radar_distance > 0.0 && telemetry.radar_distance < 92.0;

    nextState.lead_target_locked = targetAhead;
    nextState.cut_in_warning = telemetry.cut_in_active && telemetry.radar_distance < 65.0;
    nextState.cut_in_direction = telemetry.cut_in_direction;

    if (!targetAhead) {
        nextState.following_time_seconds = 99.9;
        nextState.ttc_seconds = 999.0;
        nextState.following_status_level = "Acik";
        return;
    }

    // 3. Kendi aracımız ile öndeki araç arasındaki takip mesafesi süresini (saniye) hesapla
    double ego_ms = telemetry.speed_kmh / 3.6;
    double lead_ms = estimatedLeadSpeed / 3.6;
    double closing_ms = ego_ms - lead_ms;

    if (ego_ms > 0.5) {
        nextState.following_time_seconds = telemetry.radar_distance / ego_ms;
    } else {
        // Araç durma hızındayken fiziksel tampon yakınlığına göre eşdeğer süre gösterimi
        if (telemetry.radar_distance <= 8.0) {
            nextState.following_time_seconds = 0.4;
        } else if (telemetry.radar_distance <= 16.0) {
            nextState.following_time_seconds = 1.3;
        } else {
            nextState.following_time_seconds = 3.5;
        }
    }

    // Çarpışmaya kalan bağıl süre (TTC)
    if (closing_ms > 0.35) {
        nextState.ttc_seconds = telemetry.radar_distance / closing_ms;
    } else {
        nextState.ttc_seconds = 999.0;
    }

    // 4. Takip Mesafesi Renk Seviyesi Sınıflandırması:
    // - KIRMIZI ("Kritik"): Öndeki araçla neredeyse temas / kritik çarpışma sınırı (<= 0.95 sn veya <= 11.5 m)
    // - SARI ("Yaklasma"): Güvenli takip mesafesi (< 1.85 sn) aşıldığında veya yaklaşmaya başladığında
    // - YEŞİL ("Guvenli"): Takip mesafesi aşılmadığında (>= 1.85 sn)
    if (telemetry.radar_distance <= 11.5 || nextState.following_time_seconds <= 0.95) {
        nextState.following_status_level = "Kritik";
    } else if (nextState.following_time_seconds < 1.85 ||
               (nextState.following_time_seconds < 2.25 && closing_ms > 1.8)) {
        nextState.following_status_level = "Yaklasma";
    } else {
        nextState.following_status_level = "Guvenli";
    }
}

void AdasController::processAEB(const TelemetryData &telemetry,
                                AdasDecisionState &nextState,
                                ActuatorCommand &cmd) {
    const double AEB_CRITICAL_DISTANCE_M = 9.5;
    const double AEB_CRITICAL_HEADWAY_S = 0.65;
    const double AEB_CRITICAL_TTC_S = 1.25;

    double v_ms = telemetry.speed_kmh / 3.6;
    bool inCollisionCorridor = telemetry.lead_in_ego_lane ||
                               (telemetry.cut_in_active && std::abs(telemetry.lead_lateral_pos - telemetry.ego_lateral_pos) < 0.78);

    bool prevAeb = false;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        prevAeb = m_state.aeb_active;
    }

    bool triggerCondition = (telemetry.radar_distance <= AEB_CRITICAL_DISTANCE_M ||
                             nextState.following_time_seconds <= AEB_CRITICAL_HEADWAY_S ||
                             nextState.ttc_seconds <= AEB_CRITICAL_TTC_S);

    // Histerezis: AEB bir kez devreye girdiğinde öndeki araçla hız dengelenene veya güvenli tampona çıkana kadar bırakmaz
    bool holdCondition = prevAeb &&
                         (telemetry.speed_kmh > nextState.calculated_lead_speed_kmh + 1.0 ||
                          telemetry.radar_distance <= 11.0 ||
                          nextState.following_time_seconds <= 0.90);

    bool dangerDetected = inCollisionCorridor && (v_ms > 0.5) && (telemetry.radar_distance > 0.0) &&
                          (triggerCondition || holdCondition);

    if (dangerDetected) {
        nextState.aeb_active = true;
        nextState.following_status_level = "Kritik";
        cmd.aeb_brake_active = true;
        cmd.target_brake_pressure = 1.0;

        if (telemetry.is_gas_pressed) {
            nextState.driver_override = true;
            cmd.throttle_override = true;
        } else {
            nextState.driver_override = false;
            cmd.throttle_override = false;
        }
    } else {
        nextState.aeb_active = false;
        nextState.driver_override = false;
        cmd.aeb_brake_active = false;
        cmd.target_brake_pressure = 0.0;
        cmd.throttle_override = false;
    }
}

void AdasController::processACC(const TelemetryData &telemetry,
                                AdasDecisionState &nextState,
                                ActuatorCommand &cmd) {
    if (!telemetry.acc_enabled) {
        m_accSpeedPid.reset();
        m_accDistancePid.reset();
        m_prevAccMode = "Kapali";
        nextState.acc_active = false;
        nextState.acc_mode = "Kapali";
        nextState.acc_target_speed = telemetry.acc_set_speed;
        nextState.acc_safe_distance = 35.0;
        nextState.acc_throttle_demand = 0.0;
        nextState.acc_brake_demand = 0.0;
        cmd.acc_throttle_demand = 0.0;
        cmd.acc_brake_demand = 0.0;
        return;
    }

    if (nextState.aeb_active) {
        m_accSpeedPid.reset();
        m_accDistancePid.reset();
        m_prevAccMode = "AEB Mudahale";
        nextState.acc_active = false;
        nextState.acc_mode = "AEB Mudahale";
        nextState.acc_target_speed = telemetry.acc_set_speed;
        cmd.acc_throttle_demand = 0.0;
        cmd.acc_brake_demand = 0.0;
        return;
    }

    if (telemetry.is_brake_pressed) {
        m_accSpeedPid.reset();
        m_accDistancePid.reset();
        m_prevAccMode = "Surucu Freni (Devre Disi)";
        nextState.acc_active = false;
        nextState.acc_mode = "Surucu Freni (Devre Disi)";
        nextState.acc_target_speed = telemetry.acc_set_speed;
        cmd.acc_throttle_demand = 0.0;
        cmd.acc_brake_demand = 0.0;
        return;
    }

    if (telemetry.is_gas_pressed) {
        m_accSpeedPid.reset();
        m_accDistancePid.reset();
        m_prevAccMode = "Surucu Hizlaniyor";
        nextState.acc_active = true;
        nextState.acc_mode = "Surucu Hizlaniyor";
        nextState.acc_target_speed = telemetry.acc_set_speed;
        cmd.acc_throttle_demand = 0.0;
        cmd.acc_brake_demand = 0.0;
        return;
    }

    nextState.acc_active = true;
    nextState.acc_target_speed = telemetry.acc_set_speed;

    // Güvenli 1.9 sn takip mesafesi hedefi (Yeşil bölgede tutacak şekilde)
    double v_ms = telemetry.speed_kmh / 3.6;
    const double timeGapSeconds = 1.9;
    const double standStillMarginM = 8.0;
    double safeDistance = standStillMarginM + (v_ms * timeGapSeconds);
    nextState.acc_safe_distance = safeDistance;

    bool leadCarInRadar = nextState.lead_target_locked && (telemetry.radar_distance < 85.0);

    if (leadCarInRadar && telemetry.radar_distance <= (safeDistance + 6.0)) {
        nextState.acc_mode = "Mesafe Takibi";
        if (m_prevAccMode != "Mesafe Takibi") {
            m_accDistancePid.reset();
            m_accSpeedPid.reset();
        }

        // Mesafe hatası + bağıl hız sönümlemesi ile PID kapalı çevrim kontrolü
        double distanceError = telemetry.radar_distance - safeDistance;
        double relativeSpeedKmh = nextState.calculated_lead_speed_kmh - telemetry.speed_kmh;
        double combinedError = distanceError + 0.35 * relativeSpeedKmh;

        double controlU = m_accDistancePid.compute(combinedError, m_lastDt);

        if (controlU >= 0.03) {
            // Ön araç bizden hızlıysa hedef ACC hızını aşmamak için hız tavanı uygula
            double speedCeiling = std::clamp((nextState.acc_target_speed - telemetry.speed_kmh) * 0.05, 0.0, 0.55);
            cmd.acc_throttle_demand = std::clamp(std::min(controlU, speedCeiling), 0.0, 0.55);
            cmd.acc_brake_demand = 0.0;
        } else if (controlU <= -0.05) {
            cmd.acc_throttle_demand = 0.0;
            cmd.acc_brake_demand = std::clamp(-controlU, 0.0, 0.80);
        } else {
            // Sabit hız / takip mesafesi koruma (yol sürtünmesini dengeleyen hafif gaz)
            cmd.acc_throttle_demand = (telemetry.speed_kmh < nextState.acc_target_speed) ? 0.10 : 0.0;
            cmd.acc_brake_demand = 0.0;
        }
    } else {
        nextState.acc_mode = "Hiz Sabitleme";
        if (m_prevAccMode != "Hiz Sabitleme") {
            m_accSpeedPid.reset();
            m_accDistancePid.reset();
        }

        // Hedef hız hatası üzerinden PID kapalı çevrim hız kontrolü
        double speedError = nextState.acc_target_speed - telemetry.speed_kmh;
        double controlU = m_accSpeedPid.compute(speedError, m_lastDt);

        if (controlU >= 0.02) {
            cmd.acc_throttle_demand = std::clamp(controlU, 0.0, 0.85);
            cmd.acc_brake_demand = 0.0;
        } else if (controlU <= -0.08) {
            cmd.acc_throttle_demand = 0.0;
            cmd.acc_brake_demand = std::clamp(-controlU, 0.0, 0.50);
        } else {
            // Hedef hızda sürtünme dengeleme
            cmd.acc_throttle_demand = 0.12;
            cmd.acc_brake_demand = 0.0;
        }
    }

    m_prevAccMode = nextState.acc_mode;
    nextState.acc_throttle_demand = cmd.acc_throttle_demand;
    nextState.acc_brake_demand = cmd.acc_brake_demand;
}

void AdasController::processSuspension(const TelemetryData &telemetry,
                                       AdasDecisionState &nextState,
                                       ActuatorCommand &cmd) {
    double v_ms = telemetry.speed_kmh / 3.6;
    double t = 999.0;
    if (v_ms > 0.5 && telemetry.obstacle_type != "Yok") {
        t = telemetry.obstacle_distance / v_ms;
    }

    if (t < 1.5) {
        if (telemetry.obstacle_type == "Cukur") {
            nextState.suspension_stiffness = 20;
            nextState.suspension_mode = "Yumusak";
        } else if (telemetry.obstacle_type == "Tumsek") {
            nextState.suspension_stiffness = 80;
            nextState.suspension_mode = "Sert";
        } else {
            nextState.suspension_stiffness = 50;
            nextState.suspension_mode = "Normal";
        }
    } else {
        nextState.suspension_stiffness = 50;
        nextState.suspension_mode = "Normal";
    }

    cmd.target_suspension_stiffness = nextState.suspension_stiffness;
}

void AdasController::processTSR(const TelemetryData &telemetry,
                                AdasDecisionState &nextState) {
    if (telemetry.speed_limit <= 0) {
        nextState.speed_warning = false;
        nextState.speed_overshoot = 0.0;
        return;
    }
    double limit_esigi = telemetry.speed_limit * 1.10;
    if (telemetry.speed_kmh > limit_esigi) {
        nextState.speed_warning = true;
        nextState.speed_overshoot = telemetry.speed_kmh - telemetry.speed_limit;
    } else {
        nextState.speed_warning = false;
        nextState.speed_overshoot = 0.0;
    }
}

void AdasController::processLDW(const TelemetryData &telemetry,
                                AdasDecisionState &nextState) {
    // Yeni şeride sinyalli geçiş yapıldıktan sonra araç şerit merkezine oturana kadar uyarıyı bastır
    if (telemetry.signaled_lane_change_active) {
        nextState.ldw_warning = false;
        nextState.ldw_suppressed = true;
        nextState.ldw_status_text = "Bilincli Serit Degisimi";
        return;
    }

    if (telemetry.lane_offset < -0.5) {
        // Sola kayma veya sağ şeride sinyalli girişin ikinci yarısı (-1.8m -> 0m)
        bool intentional = telemetry.left_signal || (telemetry.right_signal && !telemetry.steer_left);
        if (intentional) {
            nextState.ldw_warning = false;
            nextState.ldw_suppressed = true;
            nextState.ldw_status_text = "Bilincli Serit Degisimi";
        } else {
            nextState.ldw_warning = true;
            nextState.ldw_suppressed = false;
            nextState.ldw_status_text = "Serit Ihlali";
        }
    } else if (telemetry.lane_offset > 0.5) {
        // Sağa kayma veya sol şeride sinyalli girişin ikinci yarısı (+1.8m -> 0m)
        bool intentional = telemetry.right_signal || (telemetry.left_signal && !telemetry.steer_right);
        if (intentional) {
            nextState.ldw_warning = false;
            nextState.ldw_suppressed = true;
            nextState.ldw_status_text = "Bilincli Serit Degisimi";
        } else {
            nextState.ldw_warning = true;
            nextState.ldw_suppressed = false;
            nextState.ldw_status_text = "Serit Ihlali";
        }
    } else {
        nextState.ldw_warning = false;
        nextState.ldw_suppressed = false;
        nextState.ldw_status_text = "Serit Ortasinda";
    }
}

void AdasController::logStateTransitions(const AdasDecisionState &prevState,
                                         const AdasDecisionState &newState,
                                         const TelemetryData &telemetry) {
    if (!prevState.cut_in_warning && newState.cut_in_warning) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1)
            << "UYARI: " << newState.cut_in_direction
            << " şeritten araç önümüze çıktı! Ön Araç Hızı: "
            << newState.calculated_lead_speed_kmh << " km/s | Takip Süresi: "
            << newState.following_time_seconds << " sn";
        Logger::getInstance().log("ADAS", oss.str());
    }

    if (prevState.following_status_level != newState.following_status_level &&
        newState.following_status_level == "Kritik") {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2)
            << "KRİTİK TAKİP MESAFESİ: Öndeki araca çok yaklaşıldı! ("
            << newState.following_time_seconds << " sn / "
            << std::setprecision(1) << telemetry.radar_distance << "m)";
        Logger::getInstance().log("ADAS", oss.str());
    }

    if (!prevState.aeb_active && newState.aeb_active) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1)
            << "KRİTİK: AEB Acil Fren Devrede! Radar Mesafesi: "
            << telemetry.radar_distance << "m";
        Logger::getInstance().log("ADAS", oss.str());
    }

    if (!prevState.driver_override && newState.driver_override) {
        Logger::getInstance().log(
            "ADAS", "KRİTİK: Sürücü Gaz Komutu Ezildi (Manual Override)!");
    }

    if (prevState.acc_mode != newState.acc_mode) {
        std::ostringstream oss;
        oss << "ACC Modu: " << newState.acc_mode;
        if (newState.acc_active) {
            oss << " (Hedef Hız: " << static_cast<int>(newState.acc_target_speed)
                << " km/s)";
        }
        Logger::getInstance().log("ADAS", oss.str());
    }

    if (prevState.suspension_stiffness != newState.suspension_stiffness) {
        Logger::getInstance().log(
            "ADAS", "Süspansiyon Sertliği Ayarlandı: %" +
                        std::to_string(newState.suspension_stiffness) + " (" +
                        newState.suspension_mode + ")");
    }

    if (!prevState.speed_warning && newState.speed_warning) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1) << "HIZ İHLALİ: Hız sınırı ("
            << telemetry.speed_limit << " km/s) aşıldı! (+"
            << newState.speed_overshoot << " km/s)";
        Logger::getInstance().log("ADAS", oss.str());
    }

    if (!prevState.ldw_warning && newState.ldw_warning) {
        Logger::getInstance().log("ADAS",
                                  "ŞERİT İHLALİ: Sinyalsiz şerit dışına çıkıldı!");
    }

    if (!prevState.ldw_suppressed && newState.ldw_suppressed) {
        Logger::getInstance().log(
            "ADAS", "LDW: Sinyal Algılandı - Bilinçli Şerit Değişimi.");
    }
}

AdasDecisionState AdasController::getDecisionState() {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_state;
}

ActuatorCommand AdasController::getLastActuatorCommand() {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastCommand;
}
