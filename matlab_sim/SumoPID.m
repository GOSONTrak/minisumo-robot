classdef SumoPID < handle
%SUMOPID Replique fidele de esp32/lib/tools/PID.hpp
%
%   Seule difference volontaire : dt est passe en argument au lieu d'etre
%   mesure via micros(). La tache appelante (taskEncoders) etant strictement
%   periodique via vTaskDelayUntil, c'est equivalent -- et ca supprime le
%   jitter de mesure, qu'on peut reinjecter volontairement pour l'etudier.
%
%   Tout le reste est conserve tel quel, y compris les defauts :
%     - anti-windup borne par les limites de sortie uniquement
%     - premier appel apres reset() qui renvoie 0
%     - derivee sur la mesure (pas sur l'erreur)

    properties
        kp = 0
        ki = 0
        kd = 0

        setpoint     = 0
        integral     = 0
        lastError    = 0
        lastMeasured = 0
        lastOutput   = 0

        minOut = -255
        maxOut =  255

        firstCall = true
    end

    properties (SetAccess = private)
        % Decomposition du dernier calcul (diagnostic / affichage)
        termP = 0
        termI = 0
        termD = 0
        saturated = false
    end

    methods
        function obj = SumoPID(kp, ki, kd)
            obj.kp = kp;
            obj.ki = ki;
            obj.kd = kd;
        end

        function setGains(obj, kp, ki, kd)
            obj.kp = kp;
            obj.ki = ki;
            obj.kd = kd;
        end

        function setLimits(obj, minOut, maxOut)
            obj.minOut = minOut;
            obj.maxOut = maxOut;
        end

        function setSetpoint(obj, sp)
            obj.setpoint = sp;
        end

        function out = compute(obj, measured, dt)
            % --- Premier appel : initialiser sans pic derive -------------
            if obj.firstCall
                obj.lastError    = obj.setpoint - measured;
                obj.lastMeasured = measured;
                obj.firstCall    = false;
                obj.termP = 0; obj.termI = 0; obj.termD = 0;
                out = 0;
                return
            end

            if dt <= 0
                out = obj.lastOutput;
                return
            end

            err = obj.setpoint - measured;

            % --- Proportionnel ------------------------------------------
            obj.termP = obj.kp * err;

            % --- Integral avec anti-windup (clamping) -------------------
            obj.integral = obj.integral + err * dt;
            if obj.ki > 1e-9
                lo = obj.minOut / obj.ki;
                hi = obj.maxOut / obj.ki;
                obj.integral = min(max(obj.integral, lo), hi);
            end
            obj.termI = obj.ki * obj.integral;

            % --- Derive sur la mesure (pas de derivative kick) ----------
            obj.termD = -obj.kd * (measured - obj.lastMeasured) / dt;

            raw = obj.termP + obj.termI + obj.termD;
            out = min(max(raw, obj.minOut), obj.maxOut);
            obj.saturated = (raw ~= out);

            obj.lastError    = err;
            obj.lastMeasured = measured;
            obj.lastOutput   = out;
        end

        function reset(obj)
            obj.integral     = 0;
            obj.lastError    = 0;
            obj.lastMeasured = 0;
            obj.lastOutput   = 0;
            obj.firstCall    = true;
            obj.termP = 0; obj.termI = 0; obj.termD = 0;
        end
    end
end
