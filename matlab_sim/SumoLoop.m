classdef SumoLoop < handle
%SUMOLOOP Replique de taskEncoders (Tasks.hpp, 200 Hz, coeur 0).
%
%   Cascade exacte du firmware, dans l'ordre :
%
%     capteurs (encodeurs + gyro)
%        |
%        +--> EKF.predict(dl, dr)        <- odometrie
%        +--> EKF.updateIMU(gyro, dt)    <- correction de cap
%        |
%     consigne strategie (cmdL, cmdR en PWM)
%        |
%        +--> targetL/R en RPM
%        +--> LQR cap ou courbure, qui MODIFIE targetL/R
%        +--> PID gauche/droite sur l'erreur de RPM
%        +--> PWM = feedforward + correction PID, sature a +/-255
%
%   Les defauts du firmware sont reproduits et commutables, pour pouvoir
%   les voir a l'oeuvre :
%     optResetOnCmdChange  reset() des PID a chaque changement de consigne
%     optAntiWindupFF      anti-windup tenant compte du feedforward (OFF = firmware)
%     optKFtoPID           filtrer la mesure RPM avant le PID (absent du firmware)

    properties (Constant)
        DT             = 0.005                  % RTOSConfig::PERIOD_ENCODER
        SPEED_MAX_RPM_L = 150
        SPEED_MAX_RPM_R = 142
        RPM_PER_PWM    = 150 / 255
        B_RAD          = 350 / (255 * 92.66)    % (rad/s)/PWM, cf LQR.hpp
    end

    properties
        plant
        pidL
        pidR
        lqr
        ekf
        kfL
        kfR

        % --- Options de boucle ---
        scenario           = 'Echelon de vitesse'
        optLQR             = true
        optIMU             = true
        optResetOnCmdChange = true    % comportement firmware
        optAntiWindupFF    = false    % OFF = comportement firmware
        optKFtoPID         = false
        gyroDeadbandDps    = 1.0      % Tasks.hpp:626
        gyroBiasEstDps     = 0        % calibration gyro supposee

        % Arret d'urgence : force la consigne a zero quelle que soit la
        % strategie en cours. Equivalent de la commande MQTT STOP (retour en
        % STANDBY) et de l'appui long sur le bouton poussoir.
        emergencyStop = false

        % --- Etat de boucle ---
        t            = 0
        prevCmd      = [0 0]
        headingLocked = false
        headingTarget = 0
        lastPwmL     = 0
        lastPwmR     = 0
    end

    methods
        function obj = SumoLoop()
            obj.plant = SumoPlant();
            obj.pidL  = SumoPID(2.0, 0.15, 0.0);
            obj.pidR  = SumoPID(2.0, 0.15, 0.0);
            obj.lqr   = SumoLQR();
            obj.ekf   = SumoEKF();
            obj.kfL   = SumoKF();
            obj.kfR   = SumoKF();
            obj.pidL.setLimits(-100, 100);   % main.cpp:174
            obj.pidR.setLimits(-100, 100);
            obj.reset();
        end

        function reset(obj)
            obj.t = 0;
            obj.emergencyStop = false;
            obj.prevCmd = [0 0];
            obj.headingLocked = false;
            obj.headingTarget = 0;
            obj.lastPwmL = 0;
            obj.lastPwmR = 0;
            obj.plant.reset();
            obj.pidL.reset();
            obj.pidR.reset();
            obj.ekf.reset();
            obj.kfL.reset();
            obj.kfR.reset();
        end

        function s = tick(obj)
            dt = obj.DT;

            % =============================================================
            % 1. Lecture capteurs (la physique avance d'abord d'un pas avec
            %    le PWM calcule au cycle precedent -- comme sur le robot ou
            %    la commande est appliquee puis mesuree)
            % =============================================================
            m = obj.plant.step(dt, obj.lastPwmL, obj.lastPwmR);

            % =============================================================
            % 2. Filtre de Kalman lineaire sur la vitesse roue (hors firmware)
            % =============================================================
            rpmFiltL = obj.kfL.step(m.rpmMeasL, dt);
            rpmFiltR = obj.kfR.step(m.rpmMeasR, dt);

            if obj.optKFtoPID
                rpmForPID_L = rpmFiltL;
                rpmForPID_R = rpmFiltR;
            else
                rpmForPID_L = m.rpmMeasL;
                rpmForPID_R = m.rpmMeasR;
            end

            % =============================================================
            % 3. EKF -- prediction odometrie puis correction gyro
            % =============================================================
            mmPP = obj.plant.mmPerPulse();
            obj.ekf.predict(m.pulsesL * mmPP, m.pulsesR * mmPP);

            gyroRad = (m.gyroDps - obj.gyroBiasEstDps) * pi/180;
            if obj.optIMU && abs(gyroRad) > obj.gyroDeadbandDps * pi/180
                obj.ekf.updateIMU(gyroRad, dt);
            end

            % =============================================================
            % 4. Consigne de la strategie
            % =============================================================
            [cmdL, cmdR] = sumoScenario(obj.scenario, obj.t);

            % L'arret d'urgence court-circuite la strategie -- exactement
            % comme STBY a LOW coupe les deux canaux du pont en H.
            if obj.emergencyStop
                cmdL = 0; cmdR = 0;
            end

            % --- quirk firmware Tasks.hpp:641 ---
            if obj.optResetOnCmdChange && ...
               (cmdL ~= obj.prevCmd(1) || cmdR ~= obj.prevCmd(2))
                obj.pidL.reset();
                obj.pidR.reset();
            end
            obj.prevCmd = [cmdL cmdR];

            % =============================================================
            % 5. Asservissement
            % =============================================================
            corrRPM = 0;
            thetaErr = 0;

            if cmdL == 0 && cmdR == 0
                pwmL = 0; pwmR = 0;
                obj.pidL.reset(); obj.pidR.reset();
                obj.headingLocked = false;
                targetL = 0; targetR = 0;
                ffL = 0; ffR = 0;
                pidOutL = 0; pidOutR = 0; %#ok<NASGU>
            else
                % Cible identique en RPM roue pour les deux moteurs
                targetL = (cmdL / 255) * obj.SPEED_MAX_RPM_L;
                targetR = (cmdR / 255) * obj.SPEED_MAX_RPM_L;

                if obj.optLQR && cmdL == cmdR
                    % --- Tenue de cap ---
                    if ~obj.headingLocked
                        obj.headingTarget = obj.ekf.theta;
                        obj.headingLocked = true;
                        obj.lqr.reset();
                    end
                    thetaErr = wrapPi(obj.headingTarget - obj.ekf.theta);
                    corrRPM = obj.lqr.compute(thetaErr, gyroRad) * obj.RPM_PER_PWM;
                    targetL = targetL + corrRPM;
                    targetR = targetR - corrRPM;

                elseif obj.optLQR
                    % --- Courbure constante (arc) ---
                    obj.headingLocked = false;
                    omegaRef = (cmdR - cmdL) * obj.B_RAD;
                    corrRPM = obj.lqr.computeCurve(omegaRef, gyroRad) * obj.RPM_PER_PWM;
                    targetL = targetL + corrRPM;
                    targetR = targetR - corrRPM;
                else
                    obj.lqr.reset();
                    obj.headingLocked = false;
                end

                obj.pidL.setSetpoint(targetL);
                obj.pidR.setSetpoint(targetR);

                % Feedforward pre-echelonne
                FF_SCALE_R = obj.SPEED_MAX_RPM_L / obj.SPEED_MAX_RPM_R;
                ffL = cmdL;
                ffR = round(cmdR * FF_SCALE_R);

                pidOutL = obj.pidL.compute(rpmForPID_L, dt);
                pidOutR = obj.pidR.compute(rpmForPID_R, dt);

                pwmL = ffL + pidOutL;
                pwmR = ffR + pidOutR;
            end

            pwmLsat = min(max(pwmL, -255), 255);
            pwmRsat = min(max(pwmR, -255), 255);

            % --- Anti-windup tenant compte du feedforward (correctif propose) ---
            % Le firmware ignore cette saturation : l'integrateur se charge
            % comme si la commande demandee etait passee. Active l'option pour
            % voir la difference.
            if obj.optAntiWindupFF && ~(cmdL == 0 && cmdR == 0)
                obj.backCalculate(obj.pidL, pwmL, pwmLsat, dt);
                obj.backCalculate(obj.pidR, pwmR, pwmRsat, dt);
            end

            obj.lastPwmL = pwmLsat;
            obj.lastPwmR = pwmRsat;
            obj.t = obj.t + dt;

            % =============================================================
            % 6. Journal du cycle
            % =============================================================
            s.t        = obj.t;
            s.cmdL     = cmdL;      s.cmdR    = cmdR;
            s.targetL  = targetL;   s.targetR = targetR;
            s.ffL      = ffL;       s.ffR     = ffR;
            s.pwmL     = pwmLsat;   s.pwmR    = pwmRsat;
            s.pidOutL  = pidOutL;
            s.termP    = obj.pidL.termP;
            s.termI    = obj.pidL.termI;
            s.termD    = obj.pidL.termD;
            s.rpmMeasL = m.rpmMeasL;
            s.rpmFiltL = rpmFiltL;
            s.rpmTrueL = m.rpmTrueL;
            s.rpmMeasR = m.rpmMeasR;
            s.rpmFiltR = rpmFiltR;
            s.rpmTrueR = m.rpmTrueR;
            s.gyroDps  = m.gyroDps;
            s.xTrue    = m.x;       s.yTrue   = m.y;   s.thetaTrue = m.theta;
            s.xEkf     = obj.ekf.x; s.yEkf    = obj.ekf.y; s.thetaEkf = obj.ekf.theta;
            s.posErr   = hypot(m.x - obj.ekf.x, m.y - obj.ekf.y);
            s.thetaErrEkf = wrapPi(m.theta - obj.ekf.theta);
            s.sigmaXY  = obj.ekf.sigmaXY();
            s.kalmanK  = obj.ekf.lastK;
            s.lqrCorr  = corrRPM;
            s.headErr  = thetaErr;
            s.saturated = (pwmL ~= pwmLsat) || (pwmR ~= pwmRsat);
        end
    end

    methods (Access = private)
        function backCalculate(~, pid, requested, applied, dt)
            %BACKCALCULATE Decharge l'integrateur de l'exces sature.
            excess = requested - applied;
            if excess ~= 0 && pid.ki > 1e-9
                Tt = 0.05;      % constante de temps de back-calculation (s)
                pid.integral = pid.integral - (excess / pid.ki) * (dt / Tt);
            end
        end
    end
end
