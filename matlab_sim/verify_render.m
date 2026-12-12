function verify_render()
%VERIFY_RENDER Genere un apercu PNG de l'interface pour controle visuel.

    app = SumoSim();
    app.C.slip.Value  = 0.06;      % glissement roue droite
    app.C.rgain.Value = 1.05;      % moteur droit plus rapide
    app.onParam();
    app.onScenario('Carre');

    for k = 1:2400                 % 12 s de simulation
        s = app.Loop.tick();
        app.kTick = app.kTick + 1;
        if mod(k,4) == 0, app.pushCurves(s); end
        if mod(k,10) == 0
            addpoints(app.LnTrailTrue, s.xTrue, s.yTrue, 1);
            addpoints(app.LnTrailEkf,  s.xEkf,  s.yEkf,  1);
        end
        app.errBuf(app.errIdx) = s.targetL - s.rpmTrueL;
        app.errIdx = mod(app.errIdx, numel(app.errBuf)) + 1;
    end
    app.updatePose(s.xTrue, s.yTrue, s.thetaTrue, s.xEkf, s.yEkf, s.thetaEkf);
    app.slideAxes(s.t);
    app.updateMetrics(s);
    drawnow;

    out = fullfile(fileparts(mfilename('fullpath')), 'preview.png');
    fr = getframe(app.Fig);
    imwrite(fr.cdata, out);
    fprintf('Apercu ecrit : %s\n', out);
    fprintf('%s\n', app.LblMetrics.Text);
    delete(app);
end
