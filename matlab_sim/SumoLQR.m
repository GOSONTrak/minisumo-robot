classdef SumoLQR < handle
%SUMOLQR Replique de esp32/lib/tools/LQR.hpp
%
%   Deux modes :
%     compute(theta_err, omega) -- tenue de cap (ligne droite, L == R)
%         u = -(K1*theta_err + K2*omega)
%     computeCurve(omega_ref, omega_meas) -- courbure constante (arc, L ~= R)
%         u = -K_OMEGA*(omega_ref - omega_meas)
%
%   ATTENTION : dans le firmware ces gains sont des static constexpr, donc
%   NON reglables a chaud. Ici ils sont des proprietes pour permettre le
%   tuning. Une fois les bons gains trouves, il faut soit les recopier dans
%   LQR.hpp et reflasher, soit rendre la classe C++ reglable (voir README).

    properties
        K1             = 310      % PWM / rad
        K2             = 3        % PWM / (rad/s)
        K_OMEGA        = 40       % PWM / (rad/s)
        U_MAX          = 40       % saturation PWM
        DEADBAND       = 0.009    % rad (~0.5 deg)
        DEADBAND_OMEGA = 0.05     % rad/s (~3 deg/s)
    end

    methods
        function u = compute(obj, theta_err, omega)
            if abs(theta_err) < obj.DEADBAND
                u = 0;
                return
            end
            u = -(obj.K1 * theta_err + obj.K2 * omega);
            u = min(max(u, -obj.U_MAX), obj.U_MAX);
        end

        function u = computeCurve(obj, omega_ref, omega_meas)
            omega_err = omega_ref - omega_meas;
            if abs(omega_err) < obj.DEADBAND_OMEGA
                u = 0;
                return
            end
            u = -obj.K_OMEGA * omega_err;
            u = min(max(u, -obj.U_MAX), obj.U_MAX);
        end

        function reset(~)
            % sans etat interne
        end
    end
end
