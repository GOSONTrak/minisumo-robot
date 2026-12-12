function test_headless()
%TEST_HEADLESS Verifie la physique et la regulation sans interface.
%   Sert de test de non-regression : si un chiffre part en vrille apres une
%   modification des correcteurs, ca se voit ici.

    fprintf('\n=== Simulateur mini-sumo -- validation headless ===\n\n');

    rng(42);   % reproductible

    % --- 1. Echelon de vitesse : reponse du PID ---------------------------
    L = SumoLoop();
    L.scenario = 'Echelon de vitesse';
    L.optLQR = false;
    log = runFor(L, 4.0);

    idx = log.t > 1.5;                       % regime etabli
    rpmFinal = mean(log.rpmTrueL(idx));
    cible    = 150/255 * L.SPEED_MAX_RPM_L;
    err      = cible - rpmFinal;
    overshoot = (max(log.rpmTrueL) - rpmFinal) / rpmFinal * 100;

    fprintf('1. Echelon de vitesse (consigne %.1f RPM)\n', cible);
    fprintf('   RPM etabli      : %7.2f\n', rpmFinal);
    fprintf('   Erreur statique : %7.2f RPM\n', err);
    fprintf('   Depassement     : %7.2f %%\n', overshoot);
    assert(abs(err) < 8, 'Erreur statique anormale : %.2f RPM', err);

    % --- 2. Quantification encodeur : bruit de mesure ---------------------
    bruit = std(log.rpmMeasL(idx) - log.rpmTrueL(idx));
    fprintf('\n2. Bruit de mesure encodeur\n');
    fprintf('   Ecart-type mesure-verite : %.2f RPM\n', bruit);
    fprintf('   (c''est ce bruit qui rend kd inutilisable en l''etat)\n');
    assert(bruit > 1, 'La quantification ne produit aucun bruit ?');

    % --- 3. Filtre de Kalman lineaire -------------------------------------
    bruitFiltre = std(log.rpmFiltL(idx) - log.rpmTrueL(idx));
    fprintf('\n3. Filtre de Kalman sur la vitesse roue\n');
    fprintf('   Ecart-type brut   : %.2f RPM\n', bruit);
    fprintf('   Ecart-type filtre : %.2f RPM\n', bruitFiltre);
    fprintf('   Reduction         : %.0f %%\n', (1-bruitFiltre/bruit)*100);
    assert(bruitFiltre < bruit, 'Le KF n''ameliore rien');

    % --- 4. Tenue de cap : LQR ON vs OFF ----------------------------------
    fprintf('\n4. Tenue de cap sur 4 s de ligne droite (moteur droit +8%%)\n');

    driftOff = capDrift(false);
    driftOn  = capDrift(true);
    fprintf('   LQR OFF : derive de cap = %6.2f deg\n', driftOff);
    fprintf('   LQR ON  : derive de cap = %6.2f deg\n', driftOn);
    assert(abs(driftOn) < abs(driftOff), 'Le LQR ne corrige pas la derive');

    % --- 5. EKF : erreur d'estimation avec glissement ---------------------
    L5 = SumoLoop();
    L5.scenario = 'Ligne droite (tenue de cap)';
    L5.plant.slipRight   = 0.05;    % 5 %% de glissement a droite
    L5.plant.gyroBiasDps = 0;
    log5 = runFor(L5, 5.0);

    fprintf('\n5. EKF avec 5%% de glissement roue droite\n');
    fprintf('   Distance parcourue (verite) : %.0f mm\n', ...
            hypot(log5.xTrue(end), log5.yTrue(end)));
    fprintf('   Erreur de position finale   : %.1f mm\n', log5.posErr(end));
    fprintf('   Erreur de cap finale        : %.2f deg\n', ...
            log5.thetaErrEkf(end)*180/pi);
    fprintf('   Incertitude EKF (sigma)     : %.1f mm\n', log5.sigmaXY(end));

    % --- 6. Effet du reset() sur changement de consigne -------------------
    fprintf('\n6. Creneaux de vitesse -- effet du reset() de Tasks.hpp:641\n');
    e1 = creneauxRMS(true);
    e2 = creneauxRMS(false);
    fprintf('   reset ON  (firmware) : erreur RMS = %.2f RPM\n', e1);
    fprintf('   reset OFF (corrige)  : erreur RMS = %.2f RPM\n', e2);

    fprintf('\n=== Tous les controles sont passes ===\n\n');
end

% =========================================================================
function log = runFor(L, duration)
    n = round(duration / L.DT);
    fields = {'t','rpmTrueL','rpmMeasL','rpmFiltL','pwmL','targetL', ...
              'xTrue','yTrue','thetaTrue','xEkf','yEkf','thetaEkf', ...
              'posErr','thetaErrEkf','sigmaXY','lqrCorr'};
    for f = fields
        log.(f{1}) = zeros(n,1);
    end
    for k = 1:n
        s = L.tick();
        for f = fields
            log.(f{1})(k) = s.(f{1});
        end
    end
end

% =========================================================================
function d = capDrift(lqrOn)
    rng(7);
    L = SumoLoop();
    L.scenario = 'Ligne droite (tenue de cap)';
    L.optLQR = lqrOn;
    L.plant.rightGain = 1.08;      % moteur droit 8 %% plus rapide
    lg = runFor(L, 4.0);
    d = lg.thetaTrue(end) * 180/pi;
end

% =========================================================================
function e = creneauxRMS(resetOn)
    rng(11);
    L = SumoLoop();
    L.scenario = 'Creneaux de vitesse';
    L.optLQR = false;
    L.optResetOnCmdChange = resetOn;
    lg = runFor(L, 8.0);
    idx = lg.t > 1.0;
    e = rms(lg.targetL(idx) - lg.rpmTrueL(idx));
end
