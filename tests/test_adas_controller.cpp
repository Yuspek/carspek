#include "../include/AdasController.hpp"
#include "../include/PIDController.hpp"
#include "../include/VehicleInterfaces.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>

/**
 * ============================================================================
 * ADAS KARAR MOTORU OTOMATİK BİRİM TEST PAKETİ (ISO 26262 / SIL Doğrulama)
 * ============================================================================
 * Bu test paketi, SensorSimulator veya NetworkServer olmadan yalnızca
 * MockVehiclePlatform (IVehiclePlatform) aracılığıyla AdasController ve
 * PIDController sınıflarının tüm güvenlik kritik kararlarını doğrular.
 */

class MockVehiclePlatform : public IVehiclePlatform {
public:
    TelemetryData telemetry;
    ActuatorCommand lastCommand;
    int applyCount = 0;

    TelemetryData getData() override { return telemetry; }

    void applyActuatorCommand(const ActuatorCommand& command) override {
        lastCommand = command;
        applyCount++;
    }

    void update(double /*dt_seconds*/) override {}
};

static int g_passed = 0;
static int g_failed = 0;

#define EXPECT_TRUE(cond, name)                                                \
    do {                                                                       \
        if (cond) {                                                            \
            std::cout << "[PASS] " << name << std::endl;                       \
            g_passed++;                                                        \
        } else {                                                               \
            std::cerr << "[FAIL] " << name << " (Satir: " << __LINE__ << ")"   \
                      << std::endl;                                            \
            g_failed++;                                                        \
        }                                                                      \
    } while (0)

TelemetryData makeSafeTelemetry() {
    TelemetryData t;
    t.speed_kmh = 70.0;
    t.lead_car_speed_kmh = 70.0;
    t.speed_limit = 70;
    t.radar_distance = 60.0;
    t.lead_in_ego_lane = true;
    t.ego_lateral_pos = 0.0;
    t.lead_lateral_pos = 0.0;
    t.cut_in_active = false;
    t.cut_in_direction = "Yok";
    t.obstacle_type = "Yok";
    t.obstacle_distance = 100.0;
    t.lane_offset = 0.0;
    t.is_gas_pressed = false;
    t.is_brake_pressed = false;
    t.left_signal = false;
    t.right_signal = false;
    t.acc_enabled = false;
    t.acc_set_speed = 70.0;
    return t;
}

void testPIDController() {
    PIDController pid(0.1, 0.05, 0.01, -1.0, 1.0, 5.0);

    // 1. Pozitif hata pozitif kontrol çıkışı üretmeli
    double u1 = pid.compute(10.0, 0.05);
    EXPECT_TRUE(u1 > 0.0 && u1 <= 1.0, "PID: Pozitif hata -> pozitif gaz cikisi");

    // 2. Anti-windup koruması: integral limiti (5.0) aşılmamalı
    for (int i = 0; i < 500; ++i) {
        pid.compute(100.0, 0.05);
    }
    EXPECT_TRUE(pid.getIntegral() <= 5.0 + 1e-6, "PID: Anti-windup integral tavan korumasi");

    // 3. Reset sonrası integral sıfırlanmalı
    pid.reset();
    EXPECT_TRUE(std::abs(pid.getIntegral()) < 1e-9, "PID: Reset sonrasi integral sifirlandi");

    // 4. Negatif hata negatif (fren) çıkışı üretmeli
    double uNeg = pid.compute(-20.0, 0.05);
    EXPECT_TRUE(uNeg < 0.0 && uNeg >= -1.0, "PID: Negatif hata -> negatif fren cikisi");
}

void testAEBDivisionByZeroProtection() {
    MockVehiclePlatform mock;
    AdasController controller(mock);

    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.speed_kmh = 0.0;
    mock.telemetry.radar_distance = 5.0;

    controller.processLogic(0.05);
    auto st = controller.getDecisionState();

    EXPECT_TRUE(!st.aeb_active && std::isfinite(st.ttc_seconds),
                "AEB: Hiz=0 iken sifira bolunme korumasi (NaN/Inf yok, AEB kapali)");
}

void testAEBAndManualOverride() {
    MockVehiclePlatform mock;
    AdasController controller(mock);

    // Kritik mesafe (<= 9.5m) ve sürücü gaza basılıyken AEB + Override tetiklenmeli
    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.speed_kmh = 72.0; // 20 m/s
    mock.telemetry.lead_car_speed_kmh = 20.0;
    mock.telemetry.radar_distance = 8.5;
    mock.telemetry.is_gas_pressed = true;

    controller.processLogic(0.05);
    auto st = controller.getDecisionState();

    EXPECT_TRUE(st.aeb_active && mock.lastCommand.aeb_brake_active &&
                    mock.lastCommand.target_brake_pressure == 1.0,
                "AEB: Kritik mesafede %100 acil fren tetiklendi");
    EXPECT_TRUE(st.driver_override && mock.lastCommand.throttle_override,
                "AEB: Surucu gaza basarken Manual Override (gaz ezme) aktif");

    // Histerezis testi: mesafe 10.5m'ye çıksa bile hız ön araçtan yüksekse AEB tutmaya devam etmeli
    mock.telemetry.radar_distance = 10.5;
    mock.telemetry.is_gas_pressed = false;
    controller.processLogic(0.05);
    EXPECT_TRUE(controller.getDecisionState().aeb_active,
                "AEB: Histerezis tutma kosulu (erken fren birakma engellendi)");
}

void testCutInDetection() {
    MockVehiclePlatform mock;
    AdasController controller(mock);

    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.lead_in_ego_lane = false;
    mock.telemetry.cut_in_active = true;
    mock.telemetry.cut_in_direction = "Sol";
    mock.telemetry.ego_lateral_pos = 0.0;
    mock.telemetry.lead_lateral_pos = 0.9; // <= 1.15m koridora girdi
    mock.telemetry.radar_distance = 30.0;

    controller.processLogic(0.05);
    auto st = controller.getDecisionState();

    EXPECT_TRUE(st.cut_in_warning && st.lead_target_locked,
                "Cut-In: Yan seritten one kiran arac algilandi ve hedef kilitlendi");
}

void testACCPidCruiseAndDistanceTracking() {
    MockVehiclePlatform mock;
    AdasController controller(mock);

    // 1. Ön yol açık: Hız Sabitleme (50 -> 90 km/s hızlanma talebi)
    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.acc_enabled = true;
    mock.telemetry.acc_set_speed = 90.0;
    mock.telemetry.speed_kmh = 50.0;
    mock.telemetry.radar_distance = 95.0;
    mock.telemetry.lead_in_ego_lane = false;

    controller.processLogic(0.05);
    auto stCruise = controller.getDecisionState();
    EXPECT_TRUE(stCruise.acc_active && stCruise.acc_mode == "Hiz Sabitleme" &&
                    mock.lastCommand.acc_throttle_demand > 0.2 &&
                    mock.lastCommand.acc_brake_demand == 0.0,
                "ACC PID: Bos yolda hedef hiza cikmak icin otonom gaz uretildi");

    // 2. Öndeki araç güvenli takip mesafesinden daha yakın: Mesafe Takibi (fren talebi)
    mock.telemetry.speed_kmh = 80.0;
    mock.telemetry.lead_car_speed_kmh = 45.0;
    mock.telemetry.lead_in_ego_lane = true;
    mock.telemetry.radar_distance = 24.0; // safeDistance ~ 50m -> çok yakın ama AEB değil

    controller.processLogic(0.05);
    auto stFollow = controller.getDecisionState();
    EXPECT_TRUE(stFollow.acc_active && stFollow.acc_mode == "Mesafe Takibi" &&
                    mock.lastCommand.acc_brake_demand > 0.0 &&
                    mock.lastCommand.acc_throttle_demand == 0.0,
                "ACC PID: Yavas on arac algilandiginda Mesafe Takibi otonom fren uretildi");

    // 3. Güvenlik Önceliği: Sürücü frene basarsa ACC devre dışı kalmalı
    mock.telemetry.is_brake_pressed = true;
    controller.processLogic(0.05);
    auto stBrake = controller.getDecisionState();
    EXPECT_TRUE(!stBrake.acc_active && mock.lastCommand.acc_throttle_demand == 0.0,
                "ACC Guvenlik: Surucu fren yaptiginda ACC aninda devre disi");

    // 4. Güvenlik Önceliği: AEB aktifse ACC devre dışı kalıp kontrolü AEB'ye bırakmalı
    mock.telemetry.is_brake_pressed = false;
    mock.telemetry.radar_distance = 7.0;
    controller.processLogic(0.05);
    auto stAeb = controller.getDecisionState();
    EXPECT_TRUE(stAeb.aeb_active && !stAeb.acc_active && stAeb.acc_mode == "AEB Mudahale",
                "ACC Guvenlik: AEB aktifken ACC kontrolu AEB'ye devretti");
}

void testPredictiveSuspension() {
    MockVehiclePlatform mock;
    AdasController controller(mock);

    // 1. Çukur (t = 15m / 20 m/s = 0.75s < 1.5s) -> %20 Yumuşak
    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.speed_kmh = 72.0; // 20 m/s
    mock.telemetry.obstacle_type = "Cukur";
    mock.telemetry.obstacle_distance = 15.0;
    controller.processLogic(0.05);
    EXPECT_TRUE(controller.getDecisionState().suspension_stiffness == 20 &&
                    controller.getDecisionState().suspension_mode == "Yumusak" &&
                    mock.lastCommand.target_suspension_stiffness == 20,
                "Suspansiyon: Cukur (t < 1.5s) -> %20 Yumusak");

    // 2. Tümsek (t = 15m / 20 m/s = 0.75s < 1.5s) -> %80 Sert
    mock.telemetry.obstacle_type = "Tumsek";
    controller.processLogic(0.05);
    EXPECT_TRUE(controller.getDecisionState().suspension_stiffness == 80 &&
                    controller.getDecisionState().suspension_mode == "Sert" &&
                    mock.lastCommand.target_suspension_stiffness == 80,
                "Suspansiyon: Tumsek (t < 1.5s) -> %80 Sert");

    // 3. Engel uzakta (t = 50m / 20 m/s = 2.5s >= 1.5s) -> %50 Normal
    mock.telemetry.obstacle_distance = 50.0;
    controller.processLogic(0.05);
    EXPECT_TRUE(controller.getDecisionState().suspension_stiffness == 50 &&
                    controller.getDecisionState().suspension_mode == "Normal",
                "Suspansiyon: Engel uzakta (t >= 1.5s) -> %50 Normal");
}

void testTSRAndLDW() {
    MockVehiclePlatform mock;
    AdasController controller(mock);

    // 1. TSR: 70 km/s sınırı, %10 eşiği = 77 km/s; 82 km/s'de uyarı + 12 km/s aşım
    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.speed_limit = 70;
    mock.telemetry.speed_kmh = 82.0;
    controller.processLogic(0.05);
    auto stTsr = controller.getDecisionState();
    EXPECT_TRUE(stTsr.speed_warning && std::abs(stTsr.speed_overshoot - 12.0) < 0.01,
                "TSR: Hiz siniri %10 asildiginda uyari ve asim miktari dogru");

    // 2. LDW Sinyalsiz Şerit İhlali
    mock.telemetry.lane_offset = -0.7;
    mock.telemetry.left_signal = false;
    controller.processLogic(0.05);
    auto stLdwWarn = controller.getDecisionState();
    EXPECT_TRUE(stLdwWarn.ldw_warning && !stLdwWarn.ldw_suppressed,
                "LDW: Sinyalsiz sola kaymada Serit Ihlali alarmi aktif");

    // 3. LDW Sinyalli Bilinçli Sollama (Uyarı Bastırma)
    mock.telemetry.left_signal = true;
    controller.processLogic(0.05);
    auto stLdwSup = controller.getDecisionState();
    EXPECT_TRUE(!stLdwSup.ldw_warning && stLdwSup.ldw_suppressed &&
                    stLdwSup.ldw_status_text == "Bilincli Serit Degisimi",
                "LDW: Sol sinyal acikken uyari bastirildi (Bilincli Serit Degisimi)");
}

void testRobustnessAndReset() {
    MockVehiclePlatform mock;
    AdasController controller(mock);

    // 1. Bozuk (NaN) sensör girdilerinde program çökmemeli, durum sonlu kalmalı ve sahte AEB açılmamalı
    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.speed_kmh = std::numeric_limits<double>::quiet_NaN();
    mock.telemetry.radar_distance = std::numeric_limits<double>::quiet_NaN();
    mock.telemetry.lane_offset = std::numeric_limits<double>::quiet_NaN();
    controller.processLogic(0.05);
    auto stNan = controller.getDecisionState();
    EXPECT_TRUE(!stNan.aeb_active && std::isfinite(stNan.ttc_seconds) &&
                    std::isfinite(stNan.following_time_seconds) && !stNan.ldw_warning,
                "Robustness: NaN sensor girdilerinde guvenli koruma (NaN/Inf yok, sahte AEB yok)");

    // 2. Geçersiz hız sınırı (0) -> hız ihlali uyarısı verilmemeli
    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.speed_kmh = 80.0;
    mock.telemetry.speed_limit = 0;
    controller.processLogic(0.05);
    EXPECT_TRUE(!controller.getDecisionState().speed_warning &&
                    controller.getDecisionState().speed_overshoot == 0.0,
                "Robustness: Gecersiz hiz siniri (0) iken TSR uyarisi kapali");

    // 3. AEB histerezis sonrası reset() çağrıldığında durum temizlenmeli
    // 10.5m ve 36 km/s (10 m/s) -> headway = 1.05s (> 0.65s) ve mesafe (> 9.5m),
    // yani yeni tetikleme yok; yalnızca eski AEB histerezisi (<= 11.0m) aktifse tutardı.
    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.speed_kmh = 72.0;
    mock.telemetry.lead_car_speed_kmh = 20.0;
    mock.telemetry.radar_distance = 8.0;
    controller.processLogic(0.05);
    bool wasAebActive = controller.getDecisionState().aeb_active;

    controller.reset();
    bool clearedImmediately = !controller.getDecisionState().aeb_active;

    mock.telemetry = makeSafeTelemetry();
    mock.telemetry.radar_distance = 10.5;
    mock.telemetry.speed_kmh = 36.0;
    mock.telemetry.lead_car_speed_kmh = 36.0;
    controller.processLogic(0.05);
    EXPECT_TRUE(wasAebActive && clearedImmediately && !controller.getDecisionState().aeb_active,
                "Reset: AEB histerezisi ve ic durum reset() ile temizlendi");
}

int main() {
    std::cout << "=====================================================" << std::endl;
    std::cout << "   ADAS KARAR MOTORU OTOMATIK BIRIM TESTLERI         " << std::endl;
    std::cout << "=====================================================" << std::endl;

    testPIDController();
    testAEBDivisionByZeroProtection();
    testAEBAndManualOverride();
    testCutInDetection();
    testACCPidCruiseAndDistanceTracking();
    testPredictiveSuspension();
    testTSRAndLDW();
    testRobustnessAndReset();

    std::cout << "-----------------------------------------------------" << std::endl;
    std::cout << "SONUC: " << g_passed << " BASARILI, " << g_failed << " BASARISIZ" << std::endl;
    std::cout << "=====================================================" << std::endl;

    return (g_failed == 0) ? 0 : 1;
}
