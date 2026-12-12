classdef SumoEKF < handle
%SUMOEKF Replique de esp32/lib/tools/EKF.hpp
%
%   Etat : [x (mm), y (mm), theta (rad)]
%   Prediction : odometrie differentielle (encodeurs)
%   Correction : gyroscope (cap uniquement -- K(1)=K(2)=0 comme le firmware)
%
%   La matrice de covariance est nommee Pcov et non P pour eviter toute
%   confusion avec le terme proportionnel du PID.

    properties
        % --- Etat estime ---
        x         = 0
        y         = 0
        theta     = 0
        thetaPrev = 0

        Pcov = diag([1 1 0.1])

        % --- Reglages de bruit (valeurs firmware) ---
        qXY    = 0.021     % bruit process position (mm^2 / mm parcouru)
        qTheta = 0.1       % bruit process cap      (rad^2 / rad tourne)
        rIMU   = 1e-4      % bruit mesure gyro      (rad^2)

        % --- Geometrie ---
        wheelbase  = 92.66
        slipFactor = 1.0   % SLIP_FACTOR, applique si dl et dr de signes opposes

        % --- Comparaison (hors firmware) ---
        % true  (defaut) = replique exacte du firmware : K(1)=K(2)=0, seul
        %                  theta est corrige par le gyro.
        % false = gain de Kalman complet (K(1..3)), x/y aussi corriges --
        %         sert uniquement a verifier empiriquement l'affirmation
        %         du commentaire ci-dessous (voir test_ekf_gain_comparison.m).
        restrictToTheta = true
    end

    properties (SetAccess = private)
        lastK     = 0   % gain de Kalman sur theta (diagnostic)
        lastInnov = 0   % innovation (rad)
        lastK1    = 0   % gain sur x (diagnostic, non nul seulement si restrictToTheta=false)
        lastK2xy  = 0   % gain sur y (diagnostic, non nul seulement si restrictToTheta=false)
    end

    methods
        function obj = SumoEKF()
            obj.reset();
        end

        function reset(obj)
            obj.x = 0; obj.y = 0; obj.theta = 0; obj.thetaPrev = 0;
            obj.Pcov = diag([1 1 0.1]);
            obj.lastK = 0; obj.lastInnov = 0;
        end

        function predict(obj, dl, dr)
            %PREDICT dl, dr : distances parcourues par chaque roue en mm (signees)
            d = (dl + dr) * 0.5;

            sharpTurn = (dl * dr) < 0;      % pivot sur place : les roues glissent
            if sharpTurn
                sf = obj.slipFactor;
            else
                sf = 1.0;
            end
            dTheta = (dr - dl) / obj.wheelbase * sf;

            midTheta = obj.theta + dTheta * 0.5;

            obj.thetaPrev = obj.theta;
            obj.x     = obj.x + d * cos(midTheta);
            obj.y     = obj.y + d * sin(midTheta);
            obj.theta = wrapPi(obj.theta + dTheta);

            % Jacobien du modele de mouvement
            F = [1 0 -d*sin(midTheta)
                 0 1  d*cos(midTheta)
                 0 0  1];

            % Bruit de process proportionnel au mouvement
            absD = abs(d) + abs(dTheta) * obj.wheelbase * 0.5;
            Q = diag([obj.qXY * absD, ...
                      obj.qXY * absD, ...
                      obj.qTheta * abs(dTheta) + 1e-6]);

            obj.Pcov = F * obj.Pcov * F' + Q;
        end

        function updateIMU(obj, gyroRate, dtSec)
            %UPDATEIMU gyroRate en rad/s (CCW > 0), dtSec en secondes
            zMeasured = gyroRate * dtSec;
            dThetaEnc = obj.theta - obj.thetaPrev;
            innovation = wrapPi(zMeasured - dThetaEnc);

            S = obj.Pcov(3,3) + obj.rIMU;

            if obj.restrictToTheta
                % --- Replique firmware : K(1)=K(2)=0 ------------------------
                K2 = obj.Pcov(3,3) / S;
                obj.theta = wrapPi(obj.theta + K2 * innovation);

                % P = (I - KH)P avec K = [0;0;K2], H = [0 0 1]
                s = 1 - K2;
                obj.Pcov(3,:) = obj.Pcov(3,:) * s;
                obj.Pcov(:,3) = obj.Pcov(3,:)';    % restaure la symetrie
                obj.lastK = K2;
            else
                % --- Gain complet (comparaison uniquement) ------------------
                K = obj.Pcov(:,3) / S;
                obj.x     = obj.x     + K(1) * innovation;
                obj.y     = obj.y     + K(2) * innovation;
                obj.theta = wrapPi(obj.theta + K(3) * innovation);
                obj.Pcov  = obj.Pcov - K * obj.Pcov(3,:);
                obj.lastK    = K(3);
                obj.lastK1   = K(1);
                obj.lastK2xy = K(2);
            end

            obj.Pcov = (obj.Pcov + obj.Pcov') * 0.5;
            obj.lastInnov = innovation;
        end

        function p = pose(obj)
            p = [obj.x, obj.y, obj.theta];
        end

        function s = sigmaXY(obj)
            s = sqrt(max(obj.Pcov(1,1) + obj.Pcov(2,2), 0));
        end
    end
end
