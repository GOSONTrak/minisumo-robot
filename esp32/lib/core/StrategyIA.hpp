#pragma once
#include <Arduino.h>
#include "StrategyInterface.hpp"
#include "RobotContext.hpp"
#include "IaSumo.hpp"

// ═══════════════════════════════════════════════════════════════
//  StrategyIA — stratégie pilotée par le réseau de neurones
//  (modèle Webots MEILLEUR_cdm_9400896, voir IaSumo.hpp)
//
//  Lit RobotContext, construit l'observation de l'entraînement,
//  et renvoie la commande moteurs du réseau (-255..+255).
//
//  À régler sur le vrai robot (voir le guide Obsidian « IA embarquée ESP32 ») :
//   - SIGNE_GYRO : le réseau attend + quand le robot tourne à gauche
//   - DEPART_X/Y/THETA : position de départ dans le repère du dohyo
//     (l'EKF part de (0,0,0) au démarrage)
//   - La période de taskStrategy : le réseau a été entraîné à 32 ms
// ═══════════════════════════════════════════════════════════════

class StrategyIA : public StrategyInterface {
public:
    const char* name()  const override { return "IA"; }
    LedColor    color() const override { return LedColor::GREEN; }

    void reset() override {
        _cerveau.reset();
        _phase = Phase::RESEAU;
    }

    RobotConstants::ActionCommand execute(RobotContext& ctx) override {
        ctx.setLidarEnabled(false);
        ia_sumo::Mesures m{};

        // ToF : seulement avant G/D sur la carte actuelle ; les 4 autres = « rien vu »
        for (float& t : m.tof_m) t = 1.0f;
        m.tof_m[0] = _tof_m(ctx.getTOFData(SensorPosition::FRONT_LEFT));
        m.tof_m[1] = _tof_m(ctx.getTOFData(SensorPosition::FRONT_RIGHT));

        // Lignes blanches (même convention que TrackStrategy : scalar > 0 = ligne vue)
        m.ligne[0] = _ligne(ctx.getLineData(SensorPosition::FRONT_LEFT));
        m.ligne[1] = _ligne(ctx.getLineData(SensorPosition::FRONT_RIGHT));
        m.ligne[2] = _ligne(ctx.getLineData(SensorPosition::BACK));

        // ── Réflexe de ligne (prioritaire sur le réseau) ──────────
        // Mesuré sur le robot : quand la ligne apparaît, le réseau pivote
        // à pleine vitesse (+255/-255) et ne recule qu'une fois la ligne
        // présente dans ~4 instants de son historique → trop tard, l'inertie
        // l'emmène hors du dohyo. Le réflexe recule dès le 1er instant.
        RobotConstants::ActionCommand reflexe;
        if (_reflexeLigne(m.ligne, reflexe)) {
            ctx.setState(RobotConstants::State::EVADE);
            return reflexe;
        }

        // Vitesses des roues : tr/min -> rad/s
        auto encL = ctx.getEncoderData(SensorPosition::LEFT);
        auto encR = ctx.getEncoderData(SensorPosition::RIGHT);
        m.w_g = encL.isValid ? encL.rpm * TWO_PI / 60.0f : 0.0f;
        m.w_d = encR.isValid ? encR.rpm * TWO_PI / 60.0f : 0.0f;

        // Gyro lacet : °/s -> rad/s
        SensorData imu = ctx.getIMUData();
        m.gyro_z = imu.isValid ? SIGNE_GYRO * imu.value.imu.gx * DEG_TO_RAD : 0.0f;

        // Pose EKF (mm) -> m, ramenée au centre du dohyo
        EKF::Pose p = ctx.getPose();
        const float c = cosf(DEPART_THETA), s = sinf(DEPART_THETA);
        const float xl = p.x / 1000.0f, yl = p.y / 1000.0f;
        m.x     = DEPART_X + c * xl - s * yl;
        m.y     = DEPART_Y + s * xl + c * yl;
        m.theta = DEPART_THETA + p.theta;

        float g, d;
        _cerveau.decider(m, g, d);

        ctx.setState(RobotConstants::State::ATTACK);
        return RobotConstants::ActionCommand{ (int)lroundf(g * 255.0f), (int)lroundf(d * 255.0f) };
    }

private:
    ia_sumo::CerveauIA _cerveau;

    // ── Réflexe de ligne ──────────────────────────────────────
    //  RECUL/AVANCE : s'éloigner du bord à pleine puissance
    //  PIVOT        : se tourner vers l'intérieur avant de rendre la main
    //  Durées à régler sur le dohyo (à 255 : ~6 cm par 100 ms).
    enum class Phase : uint8_t { RESEAU, RECUL, AVANCE, PIVOT };
    static constexpr uint32_t REFLEXE_RECUL_MS = 250;
    static constexpr uint32_t REFLEXE_PIVOT_MS = 150;
    static constexpr int      REFLEXE_PWM      = 255;

    Phase    _phase      = Phase::RESEAU;
    uint32_t _phaseFin   = 0;
    int      _pivotSens  = 1;    // +1 = vers la droite (CW), -1 = vers la gauche

    // Renvoie true si le réflexe pilote les moteurs ce cycle (cmd remplie).
    bool _reflexeLigne(const bool ligne[3], RobotConstants::ActionCommand& cmd) {
        const uint32_t now  = millis();
        const bool avant    = ligne[0] || ligne[1];
        const bool arriere  = ligne[2];

        // Avant ET arrière : robot soulevé ou à cheval sur un coin → on coupe
        // Quand il est reposé, le réseau repart avec un historique vide.
        if (avant && arriere) {
            _phase = Phase::RESEAU;
            _cerveau.reset();
            cmd = { 0, 0 };
            return true;
        }
        if (avant) {
            // Nouveau déclenchement, ou prolongation tant que la ligne est vue
            if (_phase == Phase::RESEAU) LOG("[IA] Reflexe ligne AVANT -> recul");
            _phase     = Phase::RECUL;
            _phaseFin  = now + REFLEXE_RECUL_MS;
            // Bord à gauche → se tourner vers la droite, et inversement
            _pivotSens = (ligne[0] && !ligne[1]) ? 1 : (ligne[1] && !ligne[0]) ? -1 : _pivotSens;
        } else if (arriere) {
            if (_phase == Phase::RECUL) {
                // En reculant, il atteint le bord arrière : on arrête de
                // reculer et on pivote tout de suite
                _phase    = Phase::PIVOT;
                _phaseFin = now + REFLEXE_PIVOT_MS;
            } else if (_phase != Phase::PIVOT) {
                if (_phase == Phase::RESEAU) LOG("[IA] Reflexe ligne ARRIERE -> avance");
                _phase    = Phase::AVANCE;
                _phaseFin = now + REFLEXE_RECUL_MS;
            }
        }

        // Fin de phase → phase suivante
        if (_phase != Phase::RESEAU && (int32_t)(now - _phaseFin) >= 0) {
            if (_phase == Phase::RECUL) {
                _phase    = Phase::PIVOT;
                _phaseFin = now + REFLEXE_PIVOT_MS;
            } else {
                // AVANCE ou PIVOT terminés : on rend la main au réseau avec un
                // historique vide (sinon il « voit » encore la ligne et pivote)
                _phase = Phase::RESEAU;
                _cerveau.reset();
                return false;
            }
        }

        switch (_phase) {
            case Phase::RECUL:  cmd = { -REFLEXE_PWM, -REFLEXE_PWM };                            return true;
            case Phase::AVANCE: cmd = {  REFLEXE_PWM,  REFLEXE_PWM };                            return true;
            case Phase::PIVOT:  cmd = {  _pivotSens * REFLEXE_PWM, -_pivotSens * REFLEXE_PWM };  return true;
            default:            return false;
        }
    }

    // Réglages du vrai robot
    static constexpr float SIGNE_GYRO   = 1.0f;    // -1 si le gyro est inversé
    static constexpr float DEPART_X     = 0.0f;    // m, depuis le centre du dohyo
    static constexpr float DEPART_Y     = -0.20f;  // m (ex. 20 cm derrière le centre)
    static constexpr float DEPART_THETA = 1.5708f; // rad (ex. robot tourné vers +y)

    static float _tof_m(const SensorData& d) {
        if (!d.isValid || d.value.scalar <= 0.0f) return 1.0f;   // rien vu
        return d.value.scalar / 1000.0f;                          // mm -> m
    }
    static bool _ligne(const SensorData& d) { return d.isValid && d.value.scalar > 0.0f; }
};
