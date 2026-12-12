classdef SumoSim < handle
%SUMOSIM Simulateur interactif du mini-sumo : vue 3D, courbes, tuning.
%
%   Lancement :   run_sim
%             ou  app = SumoSim();
%
%   Vue 3D    : robot reel (opaque) + estimation EKF (fantome transparent).
%               L'ecart entre les deux EST l'erreur d'odometrie.
%   Courbes   : vitesse roue, PWM, cap, erreur d'estimation.
%   Onglets   : PID / LQR / Filtres / Perturbations, tous reglables PENDANT
%               que la simulation tourne.

    properties
        Fig
        Loop
        Running = false
        SpeedFactor = 1

        % Graphique
        Ax3D
        AxRpm, AxPwm, AxCap, AxErr
        TfTrue, TfEkf
        LnTrailTrue, LnTrailEkf
        LnTarget, LnMeas, LnFilt, LnTrue
        LnFF, LnPid, LnTotal
        LnCapTrue, LnCapEkf, LnCapCible
        LnPosErr, LnSigma
        LblMetrics
        BtnStart, BtnPause, BtnStop

        C = struct()      % handles des controles
        VL = struct()     % handles des labels de valeur

        % Buffers
        kTick = 0
        errBuf = zeros(1,400)
        errIdx = 1
        WIN = 6           % fenetre temporelle des courbes (s)
    end

    properties (Constant)
        DOHYO_R = 385     % mm, rayon du dohyo mini-sumo (77 cm de diametre)
        FRAME_DT = 0.04   % s, periode de rafraichissement visee
    end

    % =====================================================================
    methods
        function app = SumoSim()
            app.Loop = SumoLoop();
            app.buildUI();
            app.build3D();
            app.buildCurves();
            app.onParam();
            app.doReset();
        end

        % -----------------------------------------------------------------
        function delete(app)
            app.Running = false;
            if ~isempty(app.Fig) && isvalid(app.Fig)
                delete(app.Fig);
            end
        end
    end

    % =====================================================================
    % Methodes publiques : on peut piloter l'app depuis la ligne de commande
    % (utile pour scripter une campagne de tuning ou pour les tests).
    methods

        function buildUI(app)
            app.Fig = uifigure('Name', 'Mini-sumo — simulateur PID / KF / EKF / LQR', ...
                'Position', [60 40 1560 920], 'Color', [0.96 0.96 0.97]);
            app.Fig.CloseRequestFcn = @(s,e) app.onClose();

            main = uigridlayout(app.Fig, [2 2]);
            main.RowHeight    = {48, '1x'};
            main.ColumnWidth  = {366, '1x'};
            main.Padding      = [8 8 8 8];
            main.RowSpacing   = 8;
            main.ColumnSpacing= 8;

            % ---------- Barre du haut ------------------------------------
            bar = uigridlayout(main, [1 8]);
            bar.Layout.Row = 1; bar.Layout.Column = [1 2];
            bar.ColumnWidth = {200, 86, 86, 122, 86, 112, 140, '1x'};
            bar.Padding = [4 2 4 2];
            bar.BackgroundColor = [0.99 0.99 1];

            dd = uidropdown(bar, 'Items', sumoScenario(), ...
                'Value', 'Echelon de vitesse', ...
                'ValueChangedFcn', @(s,e) app.onScenario(s.Value));
            dd.Layout.Column = 1;
            app.C.scenario = dd;

            app.BtnStart = uibutton(bar, 'Text', 'Lancer', ...
                'BackgroundColor', [0.20 0.65 0.35], 'FontColor', 'w', ...
                'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(s,e) app.onStart());
            app.BtnStart.Layout.Column = 2;

            app.BtnPause = uibutton(bar, 'Text', 'Pause', ...
                'ButtonPushedFcn', @(s,e) app.onPause());
            app.BtnPause.Layout.Column = 3;

            % Arret d'urgence : coupe les moteurs sans arreter la simulation,
            % comme la commande MQTT STOP sur le robot.
            app.BtnStop = uibutton(bar, 'state', 'Text', 'ARRET', ...
                'BackgroundColor', [0.78 0.16 0.16], 'FontColor', 'w', ...
                'FontWeight', 'bold', 'FontSize', 13, ...
                'ValueChangedFcn', @(s,e) app.onStop(s.Value));
            app.BtnStop.Layout.Column = 4;

            b = uibutton(bar, 'Text', 'Reset', ...
                'ButtonPushedFcn', @(s,e) app.doReset());
            b.Layout.Column = 5;

            b = uibutton(bar, 'Text', 'Choc lateral', ...
                'BackgroundColor', [0.85 0.45 0.15], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(s,e) app.onKick());
            b.Layout.Column = 6;

            sp = uislider(bar, 'Limits', [0.25 4], 'Value', 1, ...
                'MajorTicks', [0.25 1 2 4], ...
                'ValueChangedFcn', @(s,e) app.onSpeed(s.Value));
            sp.Layout.Column = 7;

            app.LblMetrics = uilabel(bar, 'Text', '', ...
                'FontName', 'Consolas', 'FontSize', 12);
            app.LblMetrics.Layout.Column = 8;

            % ---------- Panneau de reglages (gauche) ---------------------
            tg = uitabgroup(main);
            tg.Layout.Row = 2; tg.Layout.Column = 1;

            app.buildTabPID(uitab(tg, 'Title', 'PID'));
            app.buildTabLQR(uitab(tg, 'Title', 'LQR'));
            app.buildTabFilters(uitab(tg, 'Title', 'KF / EKF'));
            app.buildTabDisturb(uitab(tg, 'Title', 'Perturbations'));

            % ---------- Zone graphique (droite) --------------------------
            right = uigridlayout(main, [2 1]);
            right.Layout.Row = 2; right.Layout.Column = 2;
            right.RowHeight = {'1.12x', '1x'};
            right.Padding = [0 0 0 0];
            right.RowSpacing = 8;

            app.Ax3D = uiaxes(right);
            app.Ax3D.Layout.Row = 1;

            cg = uigridlayout(right, [2 2]);
            cg.Layout.Row = 2;
            cg.Padding = [0 0 0 0];
            cg.RowSpacing = 6; cg.ColumnSpacing = 10;

            app.AxRpm = uiaxes(cg); app.AxRpm.Layout.Row = 1; app.AxRpm.Layout.Column = 1;
            app.AxPwm = uiaxes(cg); app.AxPwm.Layout.Row = 1; app.AxPwm.Layout.Column = 2;
            app.AxCap = uiaxes(cg); app.AxCap.Layout.Row = 2; app.AxCap.Layout.Column = 1;
            app.AxErr = uiaxes(cg); app.AxErr.Layout.Row = 2; app.AxErr.Layout.Column = 2;
        end

        % =================================================================
        function buildTabPID(app, tab)
            g = app.mkPanel(tab, 10);
            r = 1;
            r = app.mkHeader(g, r, 'Gains — PID de vitesse (roues)');
            app.C.kp = app.mkSlider(g, r, 'kp', 0, 10, 2.0, '%.2f'); r=r+1;
            app.C.ki = app.mkSlider(g, r, 'ki', 0, 2, 0.15, '%.3f'); r=r+1;
            app.C.kd = app.mkSlider(g, r, 'kd', 0, 0.5, 0.0, '%.3f'); r=r+1;
            app.C.lim = app.mkSlider(g, r, 'Limite ±', 20, 255, 100, '%.0f'); r=r+1;

            r = app.mkHeader(g, r, 'Comportement de la boucle');
            app.C.resetOnCmd = app.mkCheck(g, r, ...
                'reset() sur changement de consigne (firmware)', true); r=r+1;
            app.C.awFF = app.mkCheck(g, r, ...
                'Anti-windup tenant compte du feedforward', false); r=r+1;
            app.C.kfToPid = app.mkCheck(g, r, ...
                'PID sur RPM filtre par le KF', false); r=r+1;

            app.mkNote(g, r, ['Astuce : mets kd a 0.05 avec le KF desactive, ' ...
                'puis active « PID sur RPM filtre ». C''est la meme experience ' ...
                'que sur le robot — la derivee est inexploitable sur une ' ...
                'mesure quantifiee.']);
        end

        % -----------------------------------------------------------------
        function buildTabLQR(app, tab)
            g = app.mkPanel(tab, 8);
            r = 1;
            r = app.mkHeader(g, r, 'Regulateur de cap');
            app.C.lqrOn = app.mkCheck(g, r, 'LQR active', true); r=r+1;
            app.C.K1 = app.mkSlider(g, r, 'K1 (PWM/rad)', 0, 800, 310, '%.0f'); r=r+1;
            app.C.K2 = app.mkSlider(g, r, 'K2 (amort.)', 0, 20, 3, '%.1f'); r=r+1;
            app.C.KOM = app.mkSlider(g, r, 'K_omega', 0, 120, 40, '%.0f'); r=r+1;
            app.C.UMAX = app.mkSlider(g, r, 'U_max (PWM)', 0, 120, 40, '%.0f'); r=r+1;
            app.C.DB = app.mkSlider(g, r, 'Zone morte (deg)', 0, 3, 0.52, '%.2f'); r=r+1;

            app.mkNote(g, r, ['Dans le firmware ces gains sont des ' ...
                'static constexpr : ils ne sont PAS reglables par MQTT. ' ...
                'Une fois les bonnes valeurs trouvees ici, il faut les ' ...
                'recopier dans LQR.hpp et reflasher — ou rendre la classe ' ...
                'reglable (voir README).']);
        end

        % -----------------------------------------------------------------
        function buildTabFilters(app, tab)
            g = app.mkPanel(tab, 12);
            r = 1;
            r = app.mkHeader(g, r, 'KF lineaire — vitesse roue');
            app.C.kfq = app.mkSlider(g, r, 'q (log10)', 2, 7, log10(2e5), '%.2f', true); r=r+1;
            app.C.kfr = app.mkSlider(g, r, 'r (RPM²)', 1, 200, 25, '%.0f'); r=r+1;

            r = app.mkHeader(g, r, 'EKF — pose (x, y, theta)');
            app.C.imuOn  = app.mkCheck(g, r, 'Correction gyroscope active', true); r=r+1;
            app.C.qXY    = app.mkSlider(g, r, 'qXY', 0, 0.2, 0.021, '%.4f'); r=r+1;
            app.C.qTheta = app.mkSlider(g, r, 'qTheta', 0, 1, 0.1, '%.3f'); r=r+1;
            app.C.rIMU   = app.mkSlider(g, r, 'rIMU (log10)', -7, -1, -4, '%.2f', true); r=r+1;
            app.C.slipF  = app.mkSlider(g, r, 'SLIP_FACTOR', 0.5, 1.5, 1.0, '%.3f'); r=r+1;
            app.C.gyroDB = app.mkSlider(g, r, 'Zone morte gyro (deg/s)', 0, 5, 1.0, '%.2f'); r=r+1;
            app.C.biasEst= app.mkSlider(g, r, 'Biais gyro estime (deg/s)', -5, 5, 0, '%.2f'); r=r+1;

            app.mkNote(g, r, ['rIMU petit = on croit le gyro et on corrige ' ...
                'fort le cap. rIMU grand = on croit l''odometrie. ' ...
                'Regarde le gain K affiche en haut : il doit monter pendant ' ...
                'les virages.']);
        end

        % -----------------------------------------------------------------
        function buildTabDisturb(app, tab)
            g = app.mkPanel(tab, 12);
            r = 1;
            r = app.mkHeader(g, r, 'Sol et mecanique');
            app.C.load  = app.mkSlider(g, r, 'Charge / frottement', 0, 1, 0, '%.2f'); r=r+1;
            app.C.slope = app.mkSlider(g, r, 'Couple resistant (RPM)', 0, 60, 0, '%.0f'); r=r+1;
            app.C.rgain = app.mkSlider(g, r, 'Gain moteur droit', 0.8, 1.2, 1.0, '%.3f'); r=r+1;
            app.C.slip  = app.mkSlider(g, r, 'Glissement roue droite', 0, 0.3, 0, '%.3f'); r=r+1;
            app.C.tau   = app.mkSlider(g, r, 'tau moteur (s)', 0.01, 0.3, 0.08, '%.3f'); r=r+1;
            app.C.dband = app.mkSlider(g, r, 'Zone morte PWM', 0, 60, 22, '%.0f'); r=r+1;

            r = app.mkHeader(g, r, 'Capteurs');
            app.C.gbias = app.mkSlider(g, r, 'Biais gyro reel (deg/s)', -5, 5, 0, '%.2f'); r=r+1;
            app.C.gnoise= app.mkSlider(g, r, 'Bruit gyro (deg/s)', 0, 5, 0.3, '%.2f'); r=r+1;
            app.C.quant = app.mkCheck(g, r, 'Quantification des encodeurs', true); r=r+1;

            app.mkNote(g, r, ['Le glissement est la perturbation la plus ' ...
                'instructive : les encodeurs ne le voient pas, donc l''EKF ' ...
                'ne peut pas le corriger. Le fantome se decolle du robot ' ...
                'sans que l''incertitude sigma n''augmente — le filtre est ' ...
                'confiant et faux.']);
        end

        % =================================================================
        %  Helpers de construction d'interface
        % =================================================================
        function g = mkPanel(~, tab, nrows)
            g = uigridlayout(tab, [nrows 3]);
            g.ColumnWidth = {148, '1x', 58};
            g.RowHeight = repmat({30}, 1, nrows);
            g.RowHeight{end} = '1x';   % derniere ligne = note explicative
            g.Padding = [8 8 8 8];
            g.RowSpacing = 5;
        end

        function r = mkHeader(~, g, r, txt)
            l = uilabel(g, 'Text', txt, 'FontWeight', 'bold', ...
                'FontColor', [0.15 0.25 0.45]);
            l.Layout.Row = r; l.Layout.Column = [1 3];
            r = r + 1;
        end

        function s = mkSlider(app, g, r, name, lo, hi, val, fmt, isLog)
            if nargin < 9, isLog = false; end
            l = uilabel(g, 'Text', name);
            l.Layout.Row = r; l.Layout.Column = 1;

            s = uislider(g, 'Limits', [lo hi], 'Value', val, ...
                'MajorTicks', [], 'MinorTicks', [], ...
                'ValueChangingFcn', @(src,ev) app.onSliderMove(name, ev.Value), ...
                'ValueChangedFcn',  @(src,ev) app.onParam());
            s.Layout.Row = r; s.Layout.Column = 2;

            v = uilabel(g, 'Text', app.fmtVal(val, fmt, isLog), ...
                'FontName', 'Consolas', 'FontSize', 11, ...
                'HorizontalAlignment', 'right');
            v.Layout.Row = r; v.Layout.Column = 3;

            key = matlab.lang.makeValidName(name);
            app.VL.(key) = struct('lbl', v, 'fmt', fmt, 'isLog', isLog);
        end

        function c = mkCheck(app, g, r, txt, val)
            c = uicheckbox(g, 'Text', txt, 'Value', val, ...
                'ValueChangedFcn', @(s,e) app.onParam());
            c.Layout.Row = r; c.Layout.Column = [1 3];
        end

        function mkNote(~, g, r, txt)
            l = uilabel(g, 'Text', txt, 'WordWrap', 'on', ...
                'FontSize', 11, 'FontColor', [0.35 0.35 0.4]);
            l.Layout.Row = r; l.Layout.Column = [1 3];
        end

        function s = fmtVal(~, val, fmt, isLog)
            if isLog
                s = sprintf('%.1e', 10^val);
            else
                s = sprintf(fmt, val);
            end
        end

        function onSliderMove(app, name, val)
            key = matlab.lang.makeValidName(name);
            if isfield(app.VL, key)
                d = app.VL.(key);
                d.lbl.Text = app.fmtVal(val, d.fmt, d.isLog);
            end
        end

        % =================================================================
        %  Scene 3D
        % =================================================================
        function build3D(app)
            ax = app.Ax3D;
            hold(ax, 'on');

            % --- Dohyo ---
            th = linspace(0, 2*pi, 120);
            R = app.DOHYO_R;
            patch(ax, 'XData', R*cos(th), 'YData', R*sin(th), ...
                'ZData', zeros(size(th)), ...
                'FaceColor', [0.13 0.13 0.15], 'EdgeColor', 'none');
            patch(ax, 'XData', R*cos(th), 'YData', R*sin(th), ...
                'ZData', 0.5*ones(size(th)), ...
                'FaceColor', 'none', 'EdgeColor', [1 1 1], 'LineWidth', 4);
            % ligne de depart
            plot3(ax, [-90 -90], [-70 70], [0.6 0.6], 'w-', 'LineWidth', 1.5);
            plot3(ax, [ 90  90], [-70 70], [0.6 0.6], 'w-', 'LineWidth', 1.5);

            % --- Robots ---
            app.TfTrue = app.makeRobot(ax, [0.20 0.45 0.85], 1.0);
            app.TfEkf  = app.makeRobot(ax, [0.95 0.55 0.10], 0.28);

            % --- Traces ---
            app.LnTrailTrue = animatedline(ax, 'Color', [0.35 0.70 1.00], ...
                'LineWidth', 2.5, 'MaximumNumPoints', 800);
            app.LnTrailEkf = animatedline(ax, 'Color', [1.00 0.70 0.20], ...
                'LineWidth', 2.5, 'LineStyle', '--', 'MaximumNumPoints', 800);

            axis(ax, 'equal');
            xlim(ax, [-R-60 R+60]); ylim(ax, [-R-60 R+60]); zlim(ax, [0 130]);
            view(ax, -32, 46);
            grid(ax, 'on');
            ax.XLabel.String = 'x (mm)';
            ax.YLabel.String = 'y (mm)';
            ax.Title.String  = 'Robot reel (bleu)   vs   estimation EKF (orange, transparent)';
            ax.Color = [0.92 0.93 0.95];
            ax.BoxStyle = 'full';
        end

        % -----------------------------------------------------------------
        function tf = makeRobot(app, ax, col, alpha)
            tf = hgtransform('Parent', ax);

            % Chassis 100 x 100 x 35 mm, pose sur les roues
            [V, F] = app.boxVF(100, 100, 35, [0 0 31]);
            patch('Parent', tf, 'Vertices', V, 'Faces', F, ...
                'FaceColor', col, 'FaceAlpha', alpha, ...
                'EdgeColor', [0.1 0.1 0.15], 'LineWidth', 0.8);

            % Lame avant inclinee
            [V, F] = app.boxVF(18, 96, 12, [56 0 12]);
            patch('Parent', tf, 'Vertices', V, 'Faces', F, ...
                'FaceColor', [0.75 0.75 0.8], 'FaceAlpha', alpha, ...
                'EdgeColor', [0.1 0.1 0.15]);

            % Roues (cylindres d'axe y)
            rw = SumoPlant.WHEEL_D / 2;
            ww = 10;
            for yc = [-1 1] * SumoPlant.WHEELBASE / 2
                [X, Y, Z] = cylinder(rw, 20);
                surface('Parent', tf, 'XData', X, ...
                    'YData', Z*ww - ww/2 + yc, 'ZData', Y + rw, ...
                    'FaceColor', [0.15 0.15 0.18], 'FaceAlpha', alpha, ...
                    'EdgeColor', 'none');
            end

            % Repere de cap
            patch('Parent', tf, ...
                'XData', [40 66 40], 'YData', [-14 0 14], 'ZData', [50 50 50], ...
                'FaceColor', [0.95 0.9 0.2], 'FaceAlpha', alpha, ...
                'EdgeColor', 'none');
        end

        function [V, F] = boxVF(~, L, W, H, c)
            V = [-L/2 -W/2 -H/2
                  L/2 -W/2 -H/2
                  L/2  W/2 -H/2
                 -L/2  W/2 -H/2
                 -L/2 -W/2  H/2
                  L/2 -W/2  H/2
                  L/2  W/2  H/2
                 -L/2  W/2  H/2] + c;
            F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
        end

        % =================================================================
        %  Courbes
        % =================================================================
        function buildCurves(app)
            N = 500;

            ax = app.AxRpm; hold(ax,'on'); grid(ax,'on');
            app.LnTarget = animatedline(ax,'Color',[0 0 0],'LineStyle','--','MaximumNumPoints',N);
            app.LnTrue   = animatedline(ax,'Color',[0.2 0.7 0.3],'LineWidth',1.6,'MaximumNumPoints',N);
            app.LnMeas   = animatedline(ax,'Color',[0.8 0.8 0.85],'MaximumNumPoints',N);
            app.LnFilt   = animatedline(ax,'Color',[0.85 0.2 0.5],'LineWidth',1.3,'MaximumNumPoints',N);
            ax.Title.String = 'Vitesse roue gauche (RPM)';
            legend(ax, [app.LnTarget app.LnTrue app.LnMeas app.LnFilt], ...
                {'consigne','vraie','mesuree','filtree KF'}, ...
                'Location','southeast','FontSize',8);

            ax = app.AxPwm; hold(ax,'on'); grid(ax,'on');
            yline(ax, 255, 'r:'); yline(ax, -255, 'r:');
            app.LnFF    = animatedline(ax,'Color',[0.5 0.5 0.55],'LineStyle','--','MaximumNumPoints',N);
            app.LnPid   = animatedline(ax,'Color',[0.85 0.35 0.1],'MaximumNumPoints',N);
            app.LnTotal = animatedline(ax,'Color',[0.1 0.3 0.8],'LineWidth',1.5,'MaximumNumPoints',N);
            ax.Title.String = 'Commande moteur gauche (PWM)';
            legend(ax, [app.LnFF app.LnPid app.LnTotal], ...
                {'feedforward','correction PID','total'}, ...
                'Location','southeast','FontSize',8);

            ax = app.AxCap; hold(ax,'on'); grid(ax,'on');
            app.LnCapCible = animatedline(ax,'Color',[0 0 0],'LineStyle','--','MaximumNumPoints',N);
            app.LnCapTrue  = animatedline(ax,'Color',[0.20 0.45 0.85],'LineWidth',1.6,'MaximumNumPoints',N);
            app.LnCapEkf   = animatedline(ax,'Color',[0.95 0.55 0.10],'LineWidth',1.3,'MaximumNumPoints',N);
            ax.Title.String = 'Cap theta (deg)';
            legend(ax, [app.LnCapCible app.LnCapTrue app.LnCapEkf], ...
                {'cible LQR','vrai','estime EKF'}, ...
                'Location','southeast','FontSize',8);

            ax = app.AxErr; hold(ax,'on'); grid(ax,'on');
            app.LnPosErr = animatedline(ax,'Color',[0.8 0.1 0.1],'LineWidth',1.6,'MaximumNumPoints',N);
            app.LnSigma  = animatedline(ax,'Color',[0.4 0.4 0.9],'LineStyle',':','LineWidth',1.4,'MaximumNumPoints',N);
            ax.Title.String = 'Erreur d''estimation EKF (mm)';
            legend(ax, [app.LnPosErr app.LnSigma], ...
                {'erreur reelle','3\sigma annonce'}, ...
                'Location','northwest','FontSize',8);
        end

        % =================================================================
        %  Parametres -> modele
        % =================================================================
        function onParam(app)
            L = app.Loop;

            L.pidL.setGains(app.C.kp.Value, app.C.ki.Value, app.C.kd.Value);
            L.pidR.setGains(app.C.kp.Value, app.C.ki.Value, app.C.kd.Value);
            lim = app.C.lim.Value;
            L.pidL.setLimits(-lim, lim);
            L.pidR.setLimits(-lim, lim);

            L.optResetOnCmdChange = app.C.resetOnCmd.Value;
            L.optAntiWindupFF     = app.C.awFF.Value;
            L.optKFtoPID          = app.C.kfToPid.Value;

            L.optLQR         = app.C.lqrOn.Value;
            L.lqr.K1         = app.C.K1.Value;
            L.lqr.K2         = app.C.K2.Value;
            L.lqr.K_OMEGA    = app.C.KOM.Value;
            L.lqr.U_MAX      = app.C.UMAX.Value;
            L.lqr.DEADBAND   = app.C.DB.Value * pi/180;

            L.kfL.q = 10^app.C.kfq.Value;   L.kfR.q = L.kfL.q;
            L.kfL.r = app.C.kfr.Value;      L.kfR.r = L.kfL.r;

            L.optIMU          = app.C.imuOn.Value;
            L.ekf.qXY         = app.C.qXY.Value;
            L.ekf.qTheta      = app.C.qTheta.Value;
            L.ekf.rIMU        = 10^app.C.rIMU.Value;
            L.ekf.slipFactor  = app.C.slipF.Value;
            L.gyroDeadbandDps = app.C.gyroDB.Value;
            L.gyroBiasEstDps  = app.C.biasEst.Value;

            P = L.plant;
            P.load         = app.C.load.Value;
            P.slopeRpm     = app.C.slope.Value;
            P.rightGain    = app.C.rgain.Value;
            P.slipRight    = app.C.slip.Value;
            P.tau          = app.C.tau.Value;
            P.deadband     = app.C.dband.Value;
            P.gyroBiasDps  = app.C.gbias.Value;
            P.gyroNoiseDps = app.C.gnoise.Value;
            P.quantize     = app.C.quant.Value;
        end

        % =================================================================
        %  Actions
        % =================================================================
        function onScenario(app, name)
            app.Loop.scenario = name;
            app.doReset();
        end

        function onSpeed(app, v)
            app.SpeedFactor = v;
        end

        function onKick(app)
            app.Loop.plant.kick(1);
        end

        function onPause(app)
            app.Running = false;
            app.BtnStart.Enable = 'on';
        end

        function onStop(app, engaged)
            %ONSTOP Arret d'urgence. La simulation continue de tourner, mais
            %   la consigne moteur est forcee a zero -- comme la commande MQTT
            %   STOP qui ramene le robot en STANDBY. Les PID sont vides et la
            %   tenue de cap relachee : au relachement, le robot repart d'un
            %   etat propre, sur le cap ou il s'est immobilise.
            app.Loop.emergencyStop = engaged;
            if engaged
                app.BtnStop.Text = 'REPRENDRE';
                app.BtnStop.BackgroundColor = [0.45 0.45 0.5];
            else
                app.BtnStop.Text = 'ARRET';
                app.BtnStop.BackgroundColor = [0.78 0.16 0.16];
            end
        end

        function onClose(app)
            app.Running = false;
            drawnow;
            delete(app.Fig);
        end

        function doReset(app)
            wasRunning = app.Running;
            app.Running = false;
            drawnow;

            app.Loop.reset();
            app.onStop(false);
            app.BtnStop.Value = false;
            app.onParam();
            app.kTick = 0;
            app.errBuf(:) = 0;
            app.errIdx = 1;

            for h = [app.LnTarget app.LnTrue app.LnMeas app.LnFilt ...
                     app.LnFF app.LnPid app.LnTotal ...
                     app.LnCapCible app.LnCapTrue app.LnCapEkf ...
                     app.LnPosErr app.LnSigma ...
                     app.LnTrailTrue app.LnTrailEkf]
                clearpoints(h);
            end

            app.updatePose(0,0,0, 0,0,0);
            for ax = [app.AxRpm app.AxPwm app.AxCap app.AxErr]
                xlim(ax, [0 app.WIN]);
            end
            drawnow;

            if wasRunning
                app.onStart();
            end
        end

        function onStart(app)
            if app.Running, return; end
            app.Running = true;
            app.BtnStart.Enable = 'off';
            app.runLoop();
        end

        % =================================================================
        %  Boucle temps reel
        % =================================================================
        function runLoop(app)
            while app.Running && isvalid(app.Fig)
                tFrame = tic;

                nSteps = max(1, round(app.SpeedFactor * app.FRAME_DT / app.Loop.DT));
                s = [];
                for k = 1:nSteps
                    s = app.Loop.tick();
                    app.kTick = app.kTick + 1;
                    if mod(app.kTick, 4) == 0
                        app.pushCurves(s);
                    end
                    if mod(app.kTick, 10) == 0
                        addpoints(app.LnTrailTrue, s.xTrue, s.yTrue, 1);
                        addpoints(app.LnTrailEkf,  s.xEkf,  s.yEkf,  1);
                    end
                    app.errBuf(app.errIdx) = s.targetL - s.rpmTrueL;
                    app.errIdx = mod(app.errIdx, numel(app.errBuf)) + 1;
                end

                if ~isempty(s)
                    app.updatePose(s.xTrue, s.yTrue, s.thetaTrue, ...
                                   s.xEkf,  s.yEkf,  s.thetaEkf);
                    app.slideAxes(s.t);
                    app.updateMetrics(s);
                end

                drawnow limitrate;

                el = toc(tFrame);
                if el < app.FRAME_DT
                    pause(app.FRAME_DT - el);
                end
            end
            if isvalid(app.Fig)
                app.BtnStart.Enable = 'on';
            end
        end

        function pushCurves(app, s)
            addpoints(app.LnTarget, s.t, s.targetL);
            addpoints(app.LnTrue,   s.t, s.rpmTrueL);
            addpoints(app.LnMeas,   s.t, s.rpmMeasL);
            addpoints(app.LnFilt,   s.t, s.rpmFiltL);

            addpoints(app.LnFF,    s.t, s.ffL);
            addpoints(app.LnPid,   s.t, s.pidOutL);
            addpoints(app.LnTotal, s.t, s.pwmL);

            % NaN quand la tenue de cap est relachee : ca coupe le trait au
            % lieu d'interpoler entre deux consignes sans rapport.
            if app.Loop.headingLocked
                addpoints(app.LnCapCible, s.t, app.Loop.headingTarget*180/pi);
            else
                addpoints(app.LnCapCible, s.t, NaN);
            end
            addpoints(app.LnCapTrue, s.t, s.thetaTrue*180/pi);
            addpoints(app.LnCapEkf,  s.t, s.thetaEkf*180/pi);

            addpoints(app.LnPosErr, s.t, s.posErr);
            addpoints(app.LnSigma,  s.t, 3*s.sigmaXY);
        end

        function slideAxes(app, t)
            if t > app.WIN
                lims = [t - app.WIN, t];
                for ax = [app.AxRpm app.AxPwm app.AxCap app.AxErr]
                    xlim(ax, lims);
                end
            end
        end

        function updatePose(app, xt, yt, tht, xe, ye, the)
            set(app.TfTrue, 'Matrix', ...
                makehgtform('translate', [xt yt 0], 'zrotate', tht));
            set(app.TfEkf, 'Matrix', ...
                makehgtform('translate', [xe ye 0], 'zrotate', the));
        end

        function updateMetrics(app, s)
            rmsErr = sqrt(mean(app.errBuf.^2));
            sat = '';
            if app.Loop.emergencyStop
                sat = '  [ARRET D''URGENCE]';
            elseif s.saturated
                sat = '  [PWM SATURE]';
            end
            app.LblMetrics.Text = sprintf( ...
                ['t=%5.2fs   erreur RPM (RMS)=%5.2f   ' ...
                 'derive EKF=%6.1f mm  (3sigma=%5.1f)   ' ...
                 'erreur cap=%6.2f deg   K=%.2f%s'], ...
                s.t, rmsErr, s.posErr, 3*s.sigmaXY, ...
                s.thetaErrEkf*180/pi, s.kalmanK, sat);
        end
    end
end
