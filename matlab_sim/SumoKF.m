classdef SumoKF < handle
%SUMOKF Filtre de Kalman LINEAIRE sur la vitesse d'une roue.
%
%   /!\ Ce filtre n'existe PAS dans le firmware. C'est une proposition.
%
%   Interet pedagogique : c'est le pendant lineaire de l'EKF. Meme structure
%   (predict / update, gain de Kalman, covariance) mais sans jacobien, parce
%   que le modele est deja lineaire. Comparer les deux cote a cote est la
%   meilleure facon de comprendre ce que le "E" de EKF ajoute.
%
%   Interet pratique : la mesure de RPM issue des encodeurs est tres
%   quantifiee. A 200 Hz et 1400 pulses/tour, une fenetre de 5 ms ne contient
%   qu'une quinzaine de pulses -- l'erreur de +/-1 pulse vaut deja +/-8 RPM.
%   C'est exactement pour ca que le terme derive du PID est inutilisable en
%   l'etat. Filtrer la mesure avant de la donner au PID rend kd exploitable.
%
%   Modele a vitesse localement constante avec acceleration inconnue :
%       etat  x = [rpm ; drpm/dt]
%       F = [1 dt ; 0 1]      H = [1 0]
%       Q = q * [dt^3/3  dt^2/2 ; dt^2/2  dt]   (bruit d'acceleration continu)
%       R = r                                   (variance de la mesure, RPM^2)
%
%   Reglage :
%       r ~ variance de quantification = (RPM par pulse)^2 / 12
%       q  plus grand  -> filtre plus reactif, plus bruite
%       q  plus petit  -> filtre plus lisse, plus en retard

    properties
        q = 2e5      % densite de bruit d'acceleration (RPM^2/s^3)
        r = 25       % variance de mesure (RPM^2)
    end

    properties (SetAccess = private)
        xhat = [0; 0]          % [rpm ; acceleration]
        Pcov = diag([100 1e4])
        K    = [0; 0]          % dernier gain de Kalman
        innovation = 0
        initialised = false
    end

    methods
        function reset(obj)
            obj.xhat = [0; 0];
            obj.Pcov = diag([100 1e4]);
            obj.K = [0; 0];
            obj.innovation = 0;
            obj.initialised = false;
        end

        function rpm = step(obj, zMeasured, dt)
            %STEP Un cycle predict + update. Renvoie le RPM filtre.
            if ~obj.initialised
                obj.xhat = [zMeasured; 0];
                obj.initialised = true;
                rpm = zMeasured;
                return
            end

            % --- Prediction ---
            F = [1 dt; 0 1];
            Q = obj.q * [dt^3/3, dt^2/2; dt^2/2, dt];

            obj.xhat = F * obj.xhat;
            obj.Pcov = F * obj.Pcov * F' + Q;

            % --- Correction ---
            H = [1 0];
            obj.innovation = zMeasured - H * obj.xhat;
            S = H * obj.Pcov * H' + obj.r;
            obj.K = (obj.Pcov * H') / S;

            obj.xhat = obj.xhat + obj.K * obj.innovation;
            obj.Pcov = (eye(2) - obj.K * H) * obj.Pcov;
            obj.Pcov = (obj.Pcov + obj.Pcov') * 0.5;

            rpm = obj.xhat(1);
        end

        function a = accel(obj)
            a = obj.xhat(2);
        end

        function s = sigma(obj)
            s = sqrt(max(obj.Pcov(1,1), 0));
        end
    end
end
