function test_ekf_gain_comparison()
%TEST_EKF_GAIN_COMPARISON Compare le gain de Kalman restreint (= firmware,
%   K(1)=K(2)=0, seul theta est corrige par le gyro) au gain complet
%   (K(1..3) plein, x/y aussi corriges par la mesure angulaire).
%
%   Verifie empiriquement l'affirmation du commentaire EKF.hpp:100-102 :
%   corriger x/y avec une mesure de cap "polluerait la position" des que
%   les covariances croisees cov(x,theta)/cov(y,theta) deviennent non
%   nulles (ce qui arrive des qu'on avance a un cap non nul).
%
%   Reutilise SumoLoop/SumoPlant tels quels -- seul obj.ekf.restrictToTheta
%   change entre les deux runs, meme scenario, meme sequence de bruit.

    fprintf('\n=== Comparaison gain de Kalman : restreint (firmware) vs complet ===\n\n');

    scenario = 'Carre';
    duration = 6.0;
    seed     = 42;

    % Sans defaut simule, encodeurs et gyro sont quasi cooherents entre eux :
    % l'innovation gyro est alors du bruit pur, rien a corriger -> les deux
    % variantes de gain donnent le meme resultat. Il faut un vrai defaut
    % (glissement roue, comme test_headless.m #5) pour que l'innovation ait
    % un biais systematique et que la difference K(1)=K(2)=0 vs complet
    % devienne visible.
    slipRight = 0.05;   % 5%% de glissement roue droite

    % Le deadband gyro (Tasks.hpp:626, 1 deg/s par defaut dans SumoLoop)
    % bloque justement la correction IMU pendant les lignes droites -- la ou
    % la covariance croisee (x,theta)/(y,theta) est la plus grande (jacobien
    % F, terme en d). A 0, on isole la seule variable qui nous interesse :
    % restrictToTheta.
    gyroDeadbandDps = 0;

    % --- Run 1 : gain restreint (comportement reel du firmware) -----------
    rng(seed);
    L1 = SumoLoop();
    L1.scenario = scenario;
    L1.plant.slipRight = slipRight;
    L1.gyroDeadbandDps = gyroDeadbandDps;
    L1.ekf.restrictToTheta = true;
    log1 = runFor(L1, duration);

    % --- Run 2 : gain complet (x/y aussi corriges) -------------------------
    rng(seed);   % meme sequence de bruit -> comparaison equitable
    L2 = SumoLoop();
    L2.scenario = scenario;
    L2.plant.slipRight = slipRight;
    L2.gyroDeadbandDps = gyroDeadbandDps;
    L2.ekf.restrictToTheta = false;
    log2 = runFor(L2, duration);

    % --- Diagnostic interne (pourquoi ca diverge ou pas) -------------------
    fprintf('Diagnostic interne (fin de run) :\n');
    fprintf('   Pcov(1,3) [cov x-theta] : %g\n', L2.ekf.Pcov(1,3));
    fprintf('   Pcov(2,3) [cov y-theta] : %g\n', L2.ekf.Pcov(2,3));
    fprintf('   Pcov(3,3) [var theta]   : %g\n', L2.ekf.Pcov(3,3));
    fprintf('   dernier K(1) [x]        : %g\n', L2.ekf.lastK1);
    fprintf('   dernier K(2) [y]        : %g\n', L2.ekf.lastK2xy);
    fprintf('   dernier K(3) [theta]    : %g\n\n', L2.ekf.lastK);

    % --- Resultats chiffres --------------------------------------------
    fprintf('Erreur de position finale :\n');
    fprintf('   Restreint (firmware) : %6.1f mm\n', log1.posErr(end));
    fprintf('   Gain complet          : %6.1f mm\n', log2.posErr(end));
    fprintf('Erreur de position moyenne :\n');
    fprintf('   Restreint (firmware) : %6.1f mm\n', mean(log1.posErr));
    fprintf('   Gain complet          : %6.1f mm\n', mean(log2.posErr));
    fprintf('Erreur de cap finale :\n');
    fprintf('   Restreint (firmware) : %6.2f deg\n', log1.thetaErrEkf(end)*180/pi);
    fprintf('   Gain complet          : %6.2f deg\n', log2.thetaErrEkf(end)*180/pi);

    if mean(log2.posErr) > mean(log1.posErr)
        fprintf(['\n-> Le gain complet degrade l''estimation de position : ' ...
                 'confirme l''affirmation du commentaire EKF.hpp.\n\n']);
    else
        fprintf(['\n-> Le gain complet ne degrade pas l''estimation ici : ' ...
                 'a re-verifier avec un autre scenario/duree.\n\n']);
    end

    % --- Visualisation ---------------------------------------------------
    figure('Name', 'EKF : gain restreint vs complet');

    subplot(1,2,1);
    plot(log1.xTrue, log1.yTrue, 'k--', 'LineWidth', 1.5); hold on;
    plot(log1.xEkf,  log1.yEkf,  'b-',  'LineWidth', 1.5);
    plot(log2.xEkf,  log2.yEkf,  'r-',  'LineWidth', 1.5);
    grid on; axis equal;
    legend('Verite terrain', 'EKF restreint (firmware)', 'EKF gain complet', ...
           'Location', 'best');
    title('Trajectoire'); xlabel('X (mm)'); ylabel('Y (mm)');

    subplot(1,2,2);
    plot(log1.t, log1.posErr, 'b-', 'LineWidth', 1.5); hold on;
    plot(log2.t, log2.posErr, 'r-', 'LineWidth', 1.5);
    grid on;
    legend('Restreint (firmware)', 'Gain complet', 'Location', 'best');
    title('Erreur de position au cours du temps');
    xlabel('temps (s)'); ylabel('erreur (mm)');
end

% =========================================================================
function log = runFor(L, duration)
    n = round(duration / L.DT);
    fields = {'t','xTrue','yTrue','thetaTrue','xEkf','yEkf','thetaEkf', ...
              'posErr','thetaErrEkf','sigmaXY'};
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
