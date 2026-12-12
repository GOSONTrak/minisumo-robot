function smoke_gui()
%SMOKE_GUI Verifie que l'interface se construit, tourne 2 s, puis se ferme.
%   Test automatisable : n'ouvre la fenetre que le temps du controle.

    fprintf('Construction de l''interface... ');
    app = SumoSim();
    fprintf('OK\n');

    assert(isvalid(app.Fig), 'La figure n''existe pas');

    % --- Quelques cycles de simulation + rafraichissement graphique ------
    fprintf('Simulation de 400 cycles avec rendu... ');
    for k = 1:400
        s = app.Loop.tick();
        if mod(k, 4) == 0
            app.pushCurves(s);
            app.updatePose(s.xTrue, s.yTrue, s.thetaTrue, ...
                           s.xEkf, s.yEkf, s.thetaEkf);
            app.updateMetrics(s);
        end
    end
    drawnow;
    fprintf('OK\n');
    fprintf('   %s\n', app.LblMetrics.Text);

    % --- Test des callbacks de reglage -----------------------------------
    fprintf('Callbacks de reglage... ');
    app.C.kp.Value = 5;
    app.C.rIMU.Value = -2;
    app.C.slip.Value = 0.1;
    app.C.lqrOn.Value = false;
    app.onParam();
    assert(app.Loop.pidL.kp == 5, 'kp non propage');
    assert(abs(app.Loop.ekf.rIMU - 1e-2) < 1e-9, 'rIMU non propage');
    assert(app.Loop.plant.slipRight == 0.1, 'glissement non propage');
    assert(~app.Loop.optLQR, 'LQR non propage');
    fprintf('OK\n');

    % --- Reset et changement de scenario ---------------------------------
    fprintf('Reset et scenarios... ');
    app.onScenario('Carre');
    assert(app.Loop.t == 0, 'Le reset n''a pas remis t a zero');
    for nm = sumoScenario()
        app.Loop.scenario = nm{1};
        app.Loop.reset();
        for k = 1:200, app.Loop.tick(); end
    end
    fprintf('OK\n');

    % --- Choc ------------------------------------------------------------
    app.onKick();
    assert(app.Loop.plant.pushTimer > 0, 'Le choc n''a pas ete injecte');

    % --- Arret d'urgence -------------------------------------------------
    fprintf('Arret d''urgence... ');
    app.Loop.scenario = 'Echelon de vitesse';
    app.Loop.reset();
    for k = 1:400, s = app.Loop.tick(); end       % 2 s, robot lance
    assert(abs(s.rpmTrueL) > 50, 'Le robot ne roule pas avant l''arret');

    app.onStop(true);
    assert(strcmp(app.BtnStop.Text, 'REPRENDRE'), 'Le bouton n''a pas change');
    for k = 1:200, s = app.Loop.tick(); end       % 1 s d'arret
    assert(s.pwmL == 0, 'Le PWM n''est pas coupe');
    assert(abs(s.rpmTrueL) < 1, 'Le robot roule encore : %.2f RPM', s.rpmTrueL);
    assert(app.Loop.pidL.integral == 0, 'L''integrateur n''a pas ete vide');

    app.onStop(false);
    assert(strcmp(app.BtnStop.Text, 'ARRET'), 'Le bouton n''est pas revenu');
    for k = 1:300, s = app.Loop.tick(); end       % 1.5 s de reprise
    assert(abs(s.rpmTrueL) > 50, 'Le robot n''est pas reparti');
    fprintf('OK (arret en <1 s, reprise propre)\n');

    delete(app);
    fprintf('\n=== Interface validee, aucune erreur ===\n\n');
end
