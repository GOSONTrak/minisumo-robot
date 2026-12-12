classdef SumoPlant < handle
%SUMOPLANT Modele physique du robot mini-sumo (verite terrain + capteurs).
%
%   Chaine simulee, dans l'ordre :
%     PWM -> zone morte (frottement sec) -> saturation
%         -> moteur du 1er ordre (constante de temps tau)
%         -> vitesse roue (RPM vrai)
%         -> glissement -> vitesse au sol
%         -> integration de la pose (x, y, theta)
%
%   Capteurs simules :
%     - encodeurs : comptage entier de pulses (quantification realiste)
%     - gyroscope : omega + biais + bruit blanc
%
%   Les proprietes de la section PERTURBATIONS sont ce que l'interface
%   manipule en direct pendant que la simulation tourne.

    properties (Constant)
        WHEEL_D    = 29.07     % mm  (RobotConstants::WHEEL_DIAMETER_MM)
        WHEELBASE  = 92.66     % mm  (RobotConstants::WHEELBASE_MM)
        PPR        = 1400      % pulses/tour (ENCODER_PPR*4*GEAR_RATIO)
        MAXRPM_L   = 150       % Tasks.hpp SPEED_MAX_RPM_L
        MAXRPM_R   = 142       % Tasks.hpp SPEED_MAX_RPM_R
    end

    properties
        % --- Etat vrai ---
        x     = 0      % mm
        y     = 0      % mm
        theta = 0      % rad
        rpmL  = 0      % RPM vrai roue gauche (rotation moteur)
        rpmR  = 0
        omega = 0      % rad/s vrai

        % --- Parametres moteur ---
        tau      = 0.08    % s, constante de temps du 1er ordre
        deadband = 22      % PWM en dessous duquel rien ne bouge

        % --- PERTURBATIONS (reglables en direct) ---
        load        = 0     % 0..1  charge/frottement, reduit la vitesse max
        slopeRpm    = 0     % RPM   couple resistant constant (pente, tapis)
        rightGain   = 1.0   % 0.8..1.2  desequilibre du moteur droit
        slipRight   = 0     % 0..0.4   glissement roue droite (sol/roue)
        gyroBiasDps = 0     % deg/s biais gyro non compense
        gyroNoiseDps= 0.3   % deg/s ecart-type du bruit gyro
        quantize    = true  % quantification des encodeurs
        pushGain    = 6.0   % rad/s amplitude d'un choc lateral

        % --- Etat interne ---
        accPulseL = 0
        accPulseR = 0
        pushTimer = 0
        pushOmega = 0
    end

    methods
        function reset(obj)
            obj.x = 0; obj.y = 0; obj.theta = 0;
            obj.rpmL = 0; obj.rpmR = 0; obj.omega = 0;
            obj.accPulseL = 0; obj.accPulseR = 0;
            obj.pushTimer = 0; obj.pushOmega = 0;
        end

        function c = circumference(obj)
            c = pi * obj.WHEEL_D;      % ~91.3 mm
        end

        function m = mmPerPulse(obj)
            m = obj.circumference() / obj.PPR;   % ~0.0652 mm
        end

        function kick(obj, sgn)
            %KICK Injecte un choc lateral (impulsion de lacet) de 150 ms.
            if nargin < 2, sgn = 1; end
            obj.pushTimer = 0.15;
            obj.pushOmega = sgn * obj.pushGain;
        end

        function s = step(obj, dt, pwmL, pwmR)
            %STEP Avance la physique de dt et renvoie les mesures capteurs.

            % --- Actionneurs -------------------------------------------
            pwmL = min(max(pwmL, -255), 255);
            pwmR = min(max(pwmR, -255), 255);

            effL = obj.applyDeadband(pwmL);
            effR = obj.applyDeadband(pwmR);

            loadFactor = 1 - 0.6 * obj.load;

            ssL = (effL / 255) * obj.MAXRPM_L * loadFactor - obj.slopeRpm;
            ssR = (effR / 255) * obj.MAXRPM_R * obj.rightGain * loadFactor ...
                  - obj.slopeRpm;

            % Le couple resistant ne peut pas faire reculer un moteur a l'arret
            if effL == 0, ssL = 0; end
            if effR == 0, ssR = 0; end

            a = dt / obj.tau;
            obj.rpmL = obj.rpmL + (ssL - obj.rpmL) * a;
            obj.rpmR = obj.rpmR + (ssR - obj.rpmR) * a;

            % --- Cinematique -------------------------------------------
            % Les encodeurs mesurent la rotation MOTEUR, la pose depend de la
            % vitesse AU SOL. Le glissement creuse l'ecart entre les deux :
            % c'est la source principale d'erreur d'odometrie.
            vL = obj.rpmL / 60 * obj.circumference();          % mm/s
            vR = obj.rpmR / 60 * obj.circumference();
            vRground = vR * (1 - obj.slipRight);

            if obj.pushTimer > 0
                obj.pushTimer = obj.pushTimer - dt;
                push = obj.pushOmega;
            else
                push = 0;
            end

            v     = (vL + vRground) * 0.5;
            obj.omega = (vRground - vL) / obj.WHEELBASE + push;

            midTheta = obj.theta + obj.omega * dt * 0.5;
            obj.x     = obj.x + v * cos(midTheta) * dt;
            obj.y     = obj.y + v * sin(midTheta) * dt;
            obj.theta = wrapPi(obj.theta + obj.omega * dt);

            % --- Encodeurs ---------------------------------------------
            obj.accPulseL = obj.accPulseL + obj.rpmL / 60 * dt * obj.PPR;
            obj.accPulseR = obj.accPulseR + obj.rpmR / 60 * dt * obj.PPR;

            if obj.quantize
                nL = fix(obj.accPulseL);   % troncature vers zero, signe correct
                nR = fix(obj.accPulseR);
                obj.accPulseL = obj.accPulseL - nL;
                obj.accPulseR = obj.accPulseR - nR;
            else
                nL = obj.accPulseL; obj.accPulseL = 0;
                nR = obj.accPulseR; obj.accPulseR = 0;
            end

            % --- Gyroscope ---------------------------------------------
            gyroDps = obj.omega * 180/pi ...
                      + obj.gyroBiasDps ...
                      + obj.gyroNoiseDps * randn();

            % --- Sortie ------------------------------------------------
            s.pulsesL  = nL;
            s.pulsesR  = nR;
            s.rpmMeasL = nL / obj.PPR / dt * 60;
            s.rpmMeasR = nR / obj.PPR / dt * 60;
            s.rpmTrueL = obj.rpmL;
            s.rpmTrueR = obj.rpmR;
            s.gyroDps  = gyroDps;
            s.gyroRad  = gyroDps * pi/180;
            s.x = obj.x; s.y = obj.y; s.theta = obj.theta;
        end
    end

    methods (Access = private)
        function e = applyDeadband(obj, pwm)
            if abs(pwm) <= obj.deadband
                e = 0;
            else
                % au-dela de la zone morte, reponse continue (pas de saut)
                e = sign(pwm) * (abs(pwm) - obj.deadband) ...
                    * 255 / (255 - obj.deadband);
            end
        end
    end
end
