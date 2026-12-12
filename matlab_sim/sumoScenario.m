function varargout = sumoScenario(name, t)
%SUMOSCENARIO Consignes moteur (cmdL, cmdR) en PWM -255..255 a l'instant t.
%
%   noms = sumoScenario()            liste des scenarios disponibles
%   [cmdL, cmdR] = sumoScenario(nom, t)
%
%   Ces consignes jouent le role de ce que produit une strategie dans
%   taskStrategy : elles entrent dans la cascade feedforward + LQR + PID.

    if nargin == 0
        varargout{1} = { ...
            'Echelon de vitesse', ...
            'Creneaux de vitesse', ...
            'Ligne droite (tenue de cap)', ...
            'Carre', ...
            'Triangle', ...
            'Pivot sur place', ...
            'Cercle (arc constant)'};
        return
    end

    switch name
        case 'Echelon de vitesse'
            % Le classique : rien pendant 0.5 s, puis plein regime.
            if t < 0.5
                c = [0 0];
            else
                c = [150 150];
            end

        case 'Creneaux de vitesse'
            % Alterne 80 <-> 180 toutes les 1.5 s.
            % C'est LE scenario qui revele le reset() de Tasks.hpp:641 :
            % a chaque creneau l'integrale est jetee et le PID rend 0
            % pendant un cycle.
            if t < 0.5
                c = [0 0];
            elseif mod(floor((t - 0.5) / 1.5), 2) == 0
                c = [80 80];
            else
                c = [180 180];
            end

        case 'Ligne droite (tenue de cap)'
            if t < 0.5
                c = [0 0];
            else
                c = [150 150];
            end

        case 'Carre'
            c = sequence(t, [ ...
                0.5, 0,    0
                2.0, 150,  150
                0.4, 0,    0
                1.1, -120, 120
                0.4, 0,    0]);

        case 'Triangle'
            c = sequence(t, [ ...
                0.5, 0,    0
                2.5, 150,  150
                0.4, 0,    0
                1.45, -120, 120
                0.4, 0,    0]);

        case 'Pivot sur place'
            if t < 0.5
                c = [0 0];
            else
                c = [-120 120];
            end

        case 'Cercle (arc constant)'
            if t < 0.5
                c = [0 0];
            else
                c = [90 170];
            end

        otherwise
            c = [0 0];
    end

    varargout{1} = c(1);
    varargout{2} = c(2);
end

% -------------------------------------------------------------------------
function c = sequence(t, tbl)
%SEQUENCE Repete en boucle une table [duree, cmdL, cmdR].
    total = sum(tbl(:,1));
    tt = mod(t, total);
    acc = 0;
    c = [0 0];
    for i = 1:size(tbl,1)
        acc = acc + tbl(i,1);
        if tt < acc
            c = tbl(i, 2:3);
            return
        end
    end
end
