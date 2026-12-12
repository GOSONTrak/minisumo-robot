function a = wrapPi(a)
%WRAPPI Ramene un angle dans ]-pi, pi].
%   Replique _wrapAngle() de EKF.hpp (boucle while, pas de mod).
    while a >  pi
        a = a - 2*pi;
    end
    while a < -pi
        a = a + 2*pi;
    end
end
