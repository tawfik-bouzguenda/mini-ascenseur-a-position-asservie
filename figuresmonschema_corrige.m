%% ETUDE ET SIMULATION DE L'ASCENSEUR - VERSION CORRIGEE
clear; close all; clc;
% Supprime les anciens points d'arret qui peuvent interrompre l'execution.
dbclear all;

if ~exist('figures_simulink', 'dir')
    mkdir('figures_simulink');
end

mdl = 'ascenseur1';
load_system(mdl);

% Noms des blocs dans le modele Simulink
nm.ref  = 'ref';
nm.dist = 'Dist';
nm.uol  = 'u0l';
nm.mode = 'mode';
nm.sw   = 'swmode';
nm.pid  = 'PID Controller';
nm.y    = 'y_out';
nm.v    = 'v_out';
nm.u    = 'u_out';
nm.r    = 'r_out';

% Parametres physiques
p.R    = 4.0;
p.Kt   = 0.03;
p.Jm   = 2.0e-5;
p.b    = 2.0e-5;
p.N    = 30;
p.r    = 0.02;
p.m    = 0.5;
p.eta  = 0.6;
p.g    = 9.81;
p.Umax = 12;
p.h    = 0.20;
p.DT   = 5e-4;

p.Km  = p.Kt / (p.R*p.b + p.Kt^2);
p.tau = p.R*p.Jm / (p.R*p.b + p.Kt^2);
p.Kv  = p.Km * p.r / p.N;

dEq      = @(mass) p.R * (mass*p.g*p.r/(p.N*p.eta)) / p.Kt;
p.D_GRAV = dEq(p.m);
p.D_LOAD = dEq(0.2);
p.FLOORS = [0, p.h, 2*p.h];

fprintf('Kv = %.6f | tau = %.5f | d_poids = %.3f V | d_charge = %.3f V\n', ...
    p.Kv, p.tau, p.D_GRAV, p.D_LOAD);

%% Configuration du modele Simulink
set_param(mdl, 'Solver', 'ode4', 'FixedStep', num2str(p.DT));
set_param([mdl '/' nm.pid], 'Controller', 'PI', 'LimitOutput', 'on', ...
    'UpperSaturationLimit', '12', 'LowerSaturationLimit', '-12');
set_param([mdl '/' nm.sw], 'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');

srcs = {nm.ref, nm.dist, nm.uol};
vars = {'ref_m', 'd_m', 'uol_m'};
for i = 1:numel(srcs)
    set_param([mdl '/' srcs{i}], 'VariableName', vars{i}, ...
        'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
end

sinks = {nm.y, nm.v, nm.u, nm.r};
names = {'y_out', 'v_out', 'u_out', 'r_out'};
for i = 1:numel(sinks)
    set_param([mdl '/' sinks{i}], 'VariableName', names{i}, 'SaveFormat', 'Array');
end

c0 = cfg0(p, nm);

%% 1) Boucle ouverte : echelon de tension
c = c0;
c.mode = 1;
c.U0 = 6;
c.Ton = 10;
c.T = 4;
c.dB = 0;
[t, y1, v1] = lire(lancer(mdl, c));

c.dB = p.D_GRAV;
[t2, y2, v2] = lire(lancer(mdl, c));

f1 = figure('Position', [100 100 950 340]);
subplot(1,2,1);
plot(t, v1*100, t2, v2*100, '--'); grid on;
xlabel('temps [s]'); ylabel('vitesse cabine [cm/s]');
title('Boucle ouverte : u = 6 V');
legend('sans perturbation', 'avec poids', 'Location', 'southeast');
subplot(1,2,2);
plot(t, y1*100, t2, y2*100, '--'); grid on;
xlabel('temps [s]'); ylabel('position [cm]');
title('Position (rampe)');
saveas(f1, 'figures_simulink/fig1_boucle_ouverte_echelon.png');

%% 2) Erreur d'arret en boucle ouverte
U0 = 6;
Ton = p.h / (p.Kv*U0);
casesLbl = {'nominal', 'avec poids', 'poids + 200 g'};
casesD = [0, p.D_GRAV, p.D_GRAV + p.D_LOAD];
errOL = zeros(1,3);
f2 = figure('Position', [100 100 950 340]);
subplot(1,2,1); hold on; grid on;
for i = 1:3
    c = c0;
    c.mode = 1;
    c.U0 = U0;
    c.Ton = Ton;
    c.T = 6;
    c.dB = casesD(i);
    [t, y] = lire(lancer(mdl, c));
    plot(t, y*100);
    errOL(i) = (p.h - y(end))*1000;
end
yline(p.h*100, 'k:');
xlabel('temps [s]'); ylabel('position [cm]');
title('Boucle ouverte : arret apres duree fixe');
legend(casesLbl, 'Location', 'southeast');
subplot(1,2,2);
bar(errOL); grid on; set(gca, 'XTickLabel', casesLbl);
ylabel('erreur d''arret [mm]'); title('Erreur N1 -> N2');
saveas(f2, 'figures_simulink/fig2_boucle_ouverte_arret.png');
fprintf('\nBoucle ouverte : erreur d''arret = %.1f mm (nominal), %.1f mm (poids), %.1f mm (poids+200 g)\n', errOL);

%% 3) Reglage de la commande P
Kps = [60 150 300 600];
f3 = figure('Position', [100 100 950 360]);
fprintf('\nCommande P (sans perturbation) :\n   Kp    tr(s)  ts2%%(s)  depass.(%%)\n');
for k = 1:numel(Kps)
    c = c0;
    c.T = 4;
    c.rT = 0.2;
    c.rA = p.h;
    c.hold = 0.2;
    c.Kp = Kps(k);
    c.Ki = 0;
    c.dB = 0;
    [t, y, ~, u, r] = lire(lancer(mdl, c));
    subplot(1,2,1); hold on; grid on; plot(t, y*100);
    subplot(1,2,2); hold on; grid on; plot(t, u);
    met = metrics(t, y, r, 0.2, p.DT);
    fprintf('  %4d   %5.2f   %5.2f    %5.1f\n', Kps(k), met.tr, met.ts, met.os);
end
subplot(1,2,1);
plot(t, r*100, 'k--'); xlabel('temps [s]'); ylabel('position [cm]');
title('Commande P : echelon N1 -> N2');
legend('Kp=60', 'Kp=150', 'Kp=300', 'Kp=600', 'consigne', 'Location', 'southeast');
subplot(1,2,2);
xlabel('temps [s]'); ylabel('tension u [V]'); title('Commande (saturee a 12 V)');
saveas(f3, 'figures_simulink/fig3_commande_P_choix_Kp.png');

%% 4) Comparaison P et PI avec perturbation
Kp = 150;
Ti = 2.0;
cd4 = c0;
cd4.T = 6;
cd4.rT = 0.2;
cd4.rA = p.h;
cd4.hold = 0.2;
cd4.dB = p.D_GRAV;
cd4.dT = 3.0;
cd4.dA = p.D_LOAD;
cd4.Kp = Kp;

cP = cd4; cP.Ki = 0;
[tP, yP, ~, uP, rP] = lire(lancer(mdl, cP));
cI = cd4; cI.Ki = Kp/Ti;
[tI, yI, ~, uI, rI] = lire(lancer(mdl, cI));

f4 = figure('Position', [100 100 1150 340]);
subplot(1,3,1);
plot(tP, yP*100, tI, yI*100, tP, rP*100, 'k--'); grid on; xline(3, ':');
xlabel('temps [s]'); ylabel('position [cm]');
title('Echelon N1 -> N2 + perturbation (t = 3 s)');
legend('P', 'PI', 'consigne', 'Location', 'southeast');
subplot(1,3,2);
plot(tP, (rP-yP)*1000, tI, (rI-yI)*1000); grid on; xline(3, ':'); ylim([-10 20]);
xlabel('temps [s]'); ylabel('erreur [mm]'); title('Erreur de position'); legend('P', 'PI');
subplot(1,3,3);
plot(tP, uP, tI, uI); grid on;
xlabel('temps [s]'); ylabel('tension u [V]'); title('Commande'); legend('P', 'PI');
saveas(f4, 'figures_simulink/fig4_P_vs_PI_perturbation.png');

% Mesures avant l'instant de la perturbation (t < 3 s)
n3 = min(numel(tP), round(3.0/p.DT));
mP = metrics(tP(1:n3), yP(1:n3), rP(1:n3), 0.2, p.DT);
mPI = metrics(tI(1:n3), yI(1:n3), rI(1:n3), 0.2, p.DT);
fprintf('\nP  (Kp=150)        : tr = %.2f s, ts = %.2f s, depassement = %.1f %%\n', mP.tr, mP.ts, mP.os);
fprintf('PI (Kp=150,Ti=2 s) : tr = %.2f s, ts = %.2f s, depassement = %.1f %%\n', mPI.tr, mPI.ts, mPI.os);
fprintf('Erreur finale apres +200 g : P = %.2f mm | PI = %.3f mm\n', ...
    (rP(end)-yP(end))*1000, (rI(end)-yI(end))*1000);

%% 5) Influence du temps integral Ti
Tis = [0.3 0.6 1.0 2.0];
f5 = figure('Position', [100 100 950 360]);
fprintf('\nCommande PI (Kp=150) selon Ti :\n   Ti(s)   tr(s)  ts2%%(s)  depass.(%%)\n');
for k = 1:numel(Tis)
    c = cd4;
    c.T = 8;
    c.Ki = Kp/Tis(k);
    [t, y, ~, ~, r] = lire(lancer(mdl, c));
    subplot(1,2,1); hold on; grid on; plot(t, y*100);
    subplot(1,2,2); hold on; grid on; plot(t, (r-y)*1000);
    met = metrics(t, y, r, 0.2, p.DT);
    fprintf('   %.1f    %5.2f   %5.2f    %5.1f\n', Tis(k), met.tr, met.ts, met.os);
end
subplot(1,2,1);
plot(t, r*100, 'k--'); xlabel('temps [s]'); ylabel('position [cm]');
title('PI : influence de Ti (Kp = 150)');
legend('0,3 s', '0,6 s', '1 s', '2 s', 'consigne', 'Location', 'southeast');
subplot(1,2,2);
ylim([-10 20]); xlabel('temps [s]'); ylabel('erreur [mm]'); title('Erreur');
saveas(f5, 'figures_simulink/fig5_PI_choix_Ti.png');

%% 6) Anti-windup
c6 = c0;
c6.T = 8;
c6.rT = 0.2;
c6.rA = 2*p.h;
c6.hold = 0.2;
c6.dB = p.D_GRAV;
c6.Kp = Kp;
c6.Ki = Kp/Ti;

cA = c6; cA.AW = 1;
[tA, yA, ~, uA, rA] = lire(lancer(mdl, cA));
cB = c6; cB.AW = 0;
[tB, yB, ~, uB] = lire(lancer(mdl, cB));

f6 = figure('Position', [100 100 950 340]);
subplot(1,2,1);
plot(tA, yA*100, tB, yB*100, '--', tA, rA*100, 'k:'); grid on;
xlabel('temps [s]'); ylabel('position [cm]');
title('Echelon N1 -> N3 (commande saturee)');
legend('PI avec anti-windup', 'PI sans anti-windup', 'consigne', 'Location', 'southeast');
subplot(1,2,2);
plot(tA, uA, tB, uB, '--'); grid on;
xlabel('temps [s]'); ylabel('tension u [V]'); title('Commande');
saveas(f6, 'figures_simulink/fig6_anti_windup.png');
fprintf('\nDepassement sur N1 -> N3 : avec anti-windup = %.1f %% | sans = %.1f %%\n', ...
    max(0,(max(yA)-2*p.h)/(2*p.h)*100), max(0,(max(yB)-2*p.h)/(2*p.h)*100));

%% 7) Mission complete : N1 -> N3 -> N2 -> N1
cm = c0;
cm.T = 19;
cm.rT = [1 7 13];
cm.rA = [p.FLOORS(3)-p.FLOORS(1), ...
         p.FLOORS(2)-p.FLOORS(3), ...
         p.FLOORS(1)-p.FLOORS(2)];
cm.hold = 1.0;
cm.dB = p.D_GRAV;
cm.dT = [4 10];
cm.dA = [p.D_LOAD -p.D_LOAD];
cm.Kp = Kp;

cmI = cm; cmI.Ki = Kp/Ti;
[tM, yM, ~, uM, rM] = lire(lancer(mdl, cmI));
cmP = cm; cmP.Ki = 0;
[tMP, yMP, ~, uMP] = lire(lancer(mdl, cmP));

f7 = figure('Position', [100 100 950 520]);
subplot(2,1,1);
plot(tM, rM*100, 'k--', tMP, yMP*100, tM, yM*100); grid on; hold on;
patch([4 10 10 4], [-5 -5 45 45], [1 0.6 0], ...
    'FaceAlpha', 0.1, 'EdgeColor', 'none');
set(gca, 'YTick', p.FLOORS*100, 'YTickLabel', {'N1','N2','N3'});
ylabel('etage'); title('Mission N1 -> N3 -> N2 -> N1');
legend('consigne', 'P', 'PI', 'charge +200 g', 'Location', 'northeast');
subplot(2,1,2);
plot(tMP, uMP, tM, uM); grid on;
xlabel('temps [s]'); ylabel('tension u [V]'); legend('P', 'PI');
saveas(f7, 'figures_simulink/fig7_mission_3_etages.png');

% Indices des instants juste avant les arrivees (6.9, 12.9 et 18.9 s)
idx = round([6.9 12.9 18.9]/p.DT) + 1;
idx = min(idx, numel(tM));
fprintf('\nMission : erreur aux 3 arrivees  P = [%.1f %.1f %.1f] mm | PI = [%.2f %.2f %.2f] mm\n', ...
    (rM(idx)-yMP(idx))*1000, (rM(idx)-yM(idx))*1000);

fprintf('\nSimulation terminee. Les figures sont dans le dossier figures_simulink.\n');

%% FONCTIONS LOCALES
function c = cfg0(p, nm)
    c = struct('nm', nm, 'T', 4, 'rT', [], 'rA', [], ...
        'dB', p.D_GRAV, 'dT', [], 'dA', [], 'hold', 0, ...
        'mode', 0, 'Kp', 150, 'Ki', 0, 'AW', 1, 'U0', 6, 'Ton', 10);
end

function M = sig(tv, av, T)
    % Construit un signal par paliers a partir des instants et increments.
    tv = tv(:);
    av = av(:);

    if numel(tv) ~= numel(av)
        error('sig:SizeMismatch', 'tv et av doivent avoir le meme nombre d''elements.');
    end
    if ~isscalar(T) || ~isfinite(T) || T <= 0
        error('sig:InvalidStopTime', 'T doit etre un scalaire positif et fini.');
    end
    if any(~isfinite(tv)) || any(~isfinite(av)) || any(tv < 0)
        error('sig:InvalidData', 'Les temps et amplitudes doivent etre finis et les temps >= 0.');
    end

    % Ne conserve que les evenements qui arrivent pendant la simulation.
    keep = (tv <= T);
    tv = tv(keep);
    av = av(keep);

    if isempty(tv)
        M = [0 0; T+1 0];
        return;
    end

    % Trie les temps et applique le meme ordre aux amplitudes.
    [tv, order] = sort(tv, 'ascend');
    av = av(order);

    % Regroupe les evenements simultanes pour obtenir des temps strictement croissants.
    [tu, ~, group] = unique(tv);
    au = accumarray(group, av, [], @sum);
    cs = cumsum(au);

    % Le signal vaut zero avant le premier evenement s'il ne commence pas a t=0.
    if tu(1) > 0
        tu = [0; tu];
        cs = [0; cs];
    end

    % Le dernier point est apres la fin de simulation et conserve la valeur finale.
    M = [tu, cs; T+1, cs(end)];

    if any(diff(M(:,1)) <= 0)
        error('sig:NonIncreasingTime', 'Les temps generes ne sont pas strictement croissants.');
    end
end

function out = lancer(mdl, c)
    f = @(x) num2str(x, '%.12g');
    T = c.T;

    assignin('base', 'Kp', c.Kp);
    assignin('base', 'Ki', c.Ki);
    assignin('base', 'Umax', 12);
    assignin('base', 'ref_m', sig(c.rT, c.rA, T));
    assignin('base', 'd_m', sig([c.hold, c.dT], [c.dB, c.dA], T));
    assignin('base', 'uol_m', sig([0, c.Ton], [c.U0, -c.U0], T));

    if c.AW
        aw = 'clamping';
    else
        aw = 'none';
    end

    set_param([mdl '/' c.nm.pid], 'P', f(c.Kp), 'I', f(c.Ki), 'AntiWindupMode', aw);
    set_param([mdl '/' c.nm.mode], 'Value', f(c.mode));
    set_param(mdl, 'StopTime', f(T));
    out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
end

function [t, y, v, u, r] = lire(out)
    t = out.tout(:);
    y = out.get('y_out'); y = y(:);
    v = out.get('v_out'); v = v(:);
    u = out.get('u_out'); u = u(:);
    r = out.get('r_out'); r = r(:);

    n = min([numel(t), numel(y), numel(v), numel(u), numel(r)]);
    t = t(1:n); y = y(1:n); v = v(1:n); u = u(1:n); r = r(1:n);
end

function m = metrics(t, y, r, t0, DT)
    t = t(:); y = y(:); r = r(:);
    n = min([numel(t), numel(y), numel(r)]);
    t = t(1:n); y = y(1:n); r = r(1:n);

    i0 = round(t0/DT) + 1;
    if i0 > n || i0 < 1
        m.tr = NaN; m.ts = NaN; m.os = NaN; m.ess = NaN;
        return;
    end

    rf = r(end);
    y0 = y(i0);
    A = rf - y0;
    if abs(A) < eps
        m.tr = NaN; m.ts = NaN; m.os = NaN; m.ess = (rf-y(end))*1000;
        return;
    end

    yy = (y(i0:end) - y0)/A;
    tt = t(i0:end) - t0;
    i10 = find(yy >= 0.1, 1, 'first');
    i90 = find(yy >= 0.9, 1, 'first');
    if isempty(i10) || isempty(i90)
        m.tr = NaN;
    else
        m.tr = tt(i90) - tt(i10);
    end

    outside = find(abs(yy - 1) > 0.02);
    if isempty(outside)
        m.ts = 0;
    elseif outside(end) == numel(tt)
        m.ts = NaN;
    else
        m.ts = tt(outside(end) + 1);
    end

    m.os = max(0, (max(yy) - 1)*100);
    m.ess = (rf - y(end))*1000;
end
