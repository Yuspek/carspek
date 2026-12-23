#ifndef PID_CONTROLLER_HPP
#define PID_CONTROLLER_HPP

/**
 * ============================================================================
 * OTOMOTİV & ROBOTİK STANDARTLARINDA PID KONTROLCÜ (Anti-Windup Korumalı)
 * ============================================================================
 * Oransal (P) + İntegral (I) + Türevsel (D) kapalı çevrim kontrolcüsü.
 * ACC (Adaptif Hız Sabitleyici) hız koruma ve mesafe takip döngülerinde
 * yumuşak, salınımsız gaz/fren talebi üretmek için kullanılır.
 */

#include <algorithm>

class PIDController {
public:
    PIDController(double kp, double ki, double kd,
                  double minOutput = -1.0, double maxOutput = 1.0,
                  double integralLimit = 10.0)
        : m_kp(kp),
          m_ki(ki),
          m_kd(kd),
          m_minOutput(minOutput),
          m_maxOutput(maxOutput),
          m_integralLimit(integralLimit) {}

    // Hata (error = hedef - ölçüm) ve zaman adımı (dt) ile kontrol çıkışı üretir
    double compute(double error, double dt) {
        if (dt <= 0.0001) {
            return std::clamp(m_kp * error, m_minOutput, m_maxOutput);
        }

        // 1. Oransal Terim (Proportional)
        double pTerm = m_kp * error;

        // 2. İntegral Terim + Anti-Windup (İntegral Şişme Koruması)
        m_integral += error * dt;
        m_integral = std::clamp(m_integral, -m_integralLimit, m_integralLimit);
        double iTerm = m_ki * m_integral;

        // 3. Türevsel Terim (Derivative — İlk adımda ani sıçrama korumalı)
        double dTerm = 0.0;
        if (!m_firstRun) {
            double derivative = (error - m_prevError) / dt;
            dTerm = m_kd * derivative;
        } else {
            m_firstRun = false;
        }
        m_prevError = error;

        double output = pTerm + iTerm + dTerm;
        return std::clamp(output, m_minOutput, m_maxOutput);
    }

    // Mod değişiminde veya sistem devre dışı kaldığında iç hafızayı temizler
    void reset() {
        m_integral = 0.0;
        m_prevError = 0.0;
        m_firstRun = true;
    }

    double getIntegral() const { return m_integral; }

private:
    double m_kp;
    double m_ki;
    double m_kd;
    double m_minOutput;
    double m_maxOutput;
    double m_integralLimit;

    double m_integral = 0.0;
    double m_prevError = 0.0;
    bool m_firstRun = true;
};

#endif // PID_CONTROLLER_HPP
