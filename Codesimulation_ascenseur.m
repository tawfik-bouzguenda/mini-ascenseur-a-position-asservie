%code matlab mini ascenceur
clear; close all; clc;
if ~exist('figures_matlab', 'dir'), mkdir('figures_matlab'); end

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

dEq    = @(mass) p.R * (mass*p.g*p.r/(p.N*p.eta)) / p.Kt;
D_GRAV = dEq(p.m);
D_LOAD = dEq(0.2);
FLOORS = [0, p.h, 2*p.h];

fprintf('Kv = %.4f m/s/V | tau = %.4f s | d_poids = %.3f V | d_charge = %.3f V\n', ...
        p.Kv, p.tau, D_GRAV, D_LOAD);

if license('test', 'Control_Toolbox')
    s = tf('s');
    G = p.Kv / (s*(p.tau*s + 1));
    disp('G(s) = Y(s)/U(s) :'); G
end

ol6 = struct('type', 'OL', 'U0', 6, 'Ton', 10);
[t,  ~, v1, ~, ~] = simulate(p, 4, @(t) 0, ol6, @(t) 0,      0);
[t2, y2, v2, ~, ~] = simulate(p, 4, @(t) 0, ol6, @(t) D_GRAV, 0);
[~,  y1] = simulate(p, 4, @(t) 0, ol6, @(t) 0, 0);

f1 = figure('Position', [100 100 950 340]);
subplot(1,2,1); plot(t, v1*100, t2, v2*100, '--'); grid on;
xlabel('temps [s]'); ylabel('vitesse cabine [cm/s]');
title('Boucle ouverte : u = 6 V'); legend('sans perturbation', 'avec poids', 'Location', 'southeast');
subplot(1,2,2); plot(t, y1*100, t2, y2*100, '--'); grid on;
xlabel('temps [s]'); ylabel('position [cm]'); title('Position (rampe)');
saveas(f1, 'figures_matlab/fig1_boucle_ouverte_echelon.png');

U0   = 6;
Ton  = p.h / (p.Kv*U0);
olT  = struct('type', 'OL', 'U0', U0, 'Ton', Ton);
casesLbl = {'nominal', 'avec poids', 'poids + 200 g'};
casesD   = {@(t) 0, @(t) D_GRAV, @(t) D_GRAV + D_LOAD};
errOL = zeros(1,3);
f2 = figure('Position', [100 100 950 340]); subplot(1,2,1); hold on; grid on;
for i = 1:3
    [t, y] = simulate(p, 6, @(t) p.h, olT, casesD{i}, 0);
    plot(t, y*100); errOL(i) = (p.h - y(end))*1000;
end
yline(p.h*100, 'k:'); xlabel('temps [s]'); ylabel('position [cm]');
title('Boucle ouverte : arret apres duree fixe'); legend(casesLbl, 'Location', 'southeast');
subplot(1,2,2); bar(errOL); grid on; set(gca, 'XTickLabel', casesLbl);
ylabel('erreur d''arret [mm]'); title('Erreur N1 -> N2');
saveas(f2, 'figures_matlab/fig2_boucle_ouverte_arret.png');
fprintf('\nBoucle ouverte : erreur d''arret = %.1f mm (nominal), %.1f mm (poids), %.1f mm (poids+200 g)\n', errOL);

Kps = [60 150 300 600];
stepN2 = @(t) (t >= 0.2) * p.h;
f3 = figure('Position', [100 100 950 360]);
fprintf('\nCommande P (sans perturbation) :\n   Kp    tr(s)  ts2%%(s)  depass.(%%)\n');
for k = 1:numel(Kps)
    ctrl = struct('type', 'P', 'Kp', Kps(k));
    [t, y, ~, u, r] = simulate(p, 4, stepN2, ctrl, @(t) 0, 0.2);
    subplot(1,2,1); hold on; grid on; plot(t, y*100);
    subplot(1,2,2); hold on; grid on; plot(t, u);
    m = metrics(t, y, r, 0.2, p.DT);
    fprintf('  %4d   %5.2f   %5.2f    %5.1f\n', Kps(k), m.tr, m.ts, m.os);
end
subplot(1,2,1); plot(t, r*100, 'k--'); xlabel('temps [s]'); ylabel('position [cm]');
title('Commande P : echelon N1 -> N2'); legend('Kp=60', 'Kp=150', 'Kp=300', 'Kp=600', 'consigne', 'Location', 'southeast');
subplot(1,2,2); xlabel('temps [s]'); ylabel('tension u [V]'); title('Commande (saturee a 12 V)');
saveas(f3, 'figures_matlab/fig3_commande_P_choix_Kp.png');

Kp = 150; Ti = 2.0;
dFun = @(t) D_GRAV + (t >= 3.0) * D_LOAD;
[tP, yP, ~, uP, rP] = simulate(p, 6, stepN2, struct('type','P','Kp',Kp), dFun, 0.2);
[tI, yI, ~, uI, rI] = simulate(p, 6, stepN2, struct('type','PI','Kp',Kp,'Ti',Ti), dFun, 0.2);

f4 = figure('Position', [100 100 1150 340]);
subplot(1,3,1); plot(tP, yP*100, tI, yI*100, tP, rP*100, 'k--'); grid on; xline(3, ':');
xlabel('temps [s]'); ylabel('position [cm]'); title('Echelon N1 -> N2 + perturbation (t = 3 s)');
legend('P', 'PI', 'consigne', 'Location', 'southeast');
subplot(1,3,2); plot(tP, (rP-yP)*1000, tI, (rI-yI)*1000); grid on; xline(3, ':'); ylim([-10 20]);
xlabel('temps [s]'); ylabel('erreur [mm]'); title('Erreur de position'); legend('P', 'PI');
subplot(1,3,3); plot(tP, uP, tI, uI); grid on; xlabel('temps [s]'); ylabel('tension u [V]');
title('Commande'); legend('P', 'PI');
saveas(f4, 'figures_matlab/fig4_P_vs_PI_perturbation.png');

n3 = round(3.0/p.DT);
mP  = metrics(tP(1:n3), yP(1:n3), rP(1:n3), 0.2, p.DT);
mPI = metrics(tI(1:n3), yI(1:n3), rI(1:n3), 0.2, p.DT);
fprintf('\nP  (Kp=150)        : tr = %.2f s, ts = %.2f s (NaN = jamais dans la bande 2%%), depassement = %.1f %%\n', mP.tr, mP.ts, mP.os);
fprintf('PI (Kp=150,Ti=2 s) : tr = %.2f s, ts = %.2f s, depassement = %.1f %%\n', mPI.tr, mPI.ts, mPI.os);
fprintf('Erreur finale apres +200 g : P = %.2f mm | PI = %.3f mm\n', (rP(end)-yP(end))*1000, (rI(end)-yI(end))*1000);

Tis = [0.3 0.6 1.0 2.0];
f5 = figure('Position', [100 100 950 360]);
fprintf('\nCommande PI (Kp=150) selon Ti :\n   Ti(s)   tr(s)  ts2%%(s)  depass.(%%)\n');
for k = 1:numel(Tis)
    [t, y, ~, ~, r] = simulate(p, 8, stepN2, struct('type','PI','Kp',Kp,'Ti',Tis(k)), dFun, 0.2);
    subplot(1,2,1); hold on; grid on; plot(t, y*100);
    subplot(1,2,2); hold on; grid on; plot(t, (r-y)*1000);
    m = metrics(t, y, r, 0.2, p.DT);
    fprintf('   %.1f    %5.2f   %5.2f    %5.1f\n', Tis(k), m.tr, m.ts, m.os);
end
subplot(1,2,1); plot(t, r*100, 'k--'); xlabel('temps [s]'); ylabel('position [cm]');
title('PI : influence de Ti (Kp = 150)'); legend('0,3 s', '0,6 s', '1 s', '2 s', 'Location', 'southeast');
subplot(1,2,2); ylim([-10 20]); xlabel('temps [s]'); ylabel('erreur [mm]'); title('Erreur');
saveas(f5, 'figures_matlab/fig5_PI_choix_Ti.png');

stepN3 = @(t) (t >= 0.2) * 2*p.h;
d0 = @(t) D_GRAV;
[tA, yA, ~, uA, rA] = simulate(p, 8, stepN3, struct('type','PI','Kp',Kp,'Ti',Ti),      d0, 0.2);
[tB, yB, ~, uB]     = simulate(p, 8, stepN3, struct('type','PInoAW','Kp',Kp,'Ti',Ti), d0, 0.2);
f6 = figure('Position', [100 100 950 340]);
subplot(1,2,1); plot(tA, yA*100, tB, yB*100, '--', tA, rA*100, 'k:'); grid on;
xlabel('temps [s]'); ylabel('position [cm]'); title('Echelon N1 -> N3 (commande saturee)');
legend('PI avec anti-windup', 'PI sans anti-windup', 'Location', 'southeast');
subplot(1,2,2); plot(tA, uA, tB, uB, '--'); grid on; xlabel('temps [s]'); ylabel('tension u [V]'); title('Commande');
saveas(f6, 'figures_matlab/fig6_anti_windup.png');
fprintf('\nDepassement sur N1 -> N3 : avec anti-windup = %.1f %% | sans = %.1f %%\n', ...
        max(0,(max(yA)-2*p.h)/(2*p.h)*100), max(0,(max(yB)-2*p.h)/(2*p.h)*100));

missionRef = @(t) FLOORS(1) + (t>=1)*(FLOORS(3)-FLOORS(1)) + (t>=7)*(FLOORS(2)-FLOORS(3)) + (t>=13)*(FLOORS(1)-FLOORS(2));
dMis = @(t) D_GRAV + (t >= 4 && t < 10) * D_LOAD;
[tM,  yM,  ~, uM,  rM] = simulate(p, 19, missionRef, struct('type','PI','Kp',Kp,'Ti',Ti), dMis, 1.0);
[tMP, yMP, ~, uMP]     = simulate(p, 19, missionRef, struct('type','P','Kp',Kp),          dMis, 1.0);
f7 = figure('Position', [100 100 950 520]);
subplot(2,1,1); plot(tM, rM*100, 'k--', tMP, yMP*100, tM, yM*100); grid on; hold on;
patch([4 10 10 4], [-5 -5 45 45], [1 0.6 0], 'FaceAlpha', 0.1, 'EdgeColor', 'none');
set(gca, 'YTick', FLOORS*100, 'YTickLabel', {'N1','N2','N3'}); ylabel('etage');
title('Mission N1 -> N3 -> N2 -> N1'); legend('consigne', 'P', 'PI', 'charge +200 g', 'Location', 'northeast');
subplot(2,1,2); plot(tMP, uMP, tM, uM); grid on; xlabel('temps [s]'); ylabel('tension u [V]'); legend('P', 'PI');
saveas(f7, 'figures_matlab/fig7_mission_3_etages.png');
idx = round([6.9 12.9 18.9]/p.DT) + 1;
fprintf('\nMission : erreur aux 3 arrivees  P = [%.1f %.1f %.1f] mm | PI = [%.2f %.2f %.2f] mm\n', ...
        (rM(idx)-yMP(idx))*1000, (rM(idx)-yM(idx))*1000);

function [t, y, v, u, r] = simulate(p, T, refFun, ctrl, distFun, hold)
    DT = p.DT; n = floor(T/DT);
    t = (0:n-1)' * DT;
    y = zeros(n,1); v = zeros(n,1); u = zeros(n,1); r = zeros(n,1);
    I = 0;
    for k = 1:n-1
        r(k) = refFun(t(k));
        e = r(k) - y(k);
        switch ctrl.type
            case 'OL'
                u(k) = ctrl.U0 * (t(k) < ctrl.Ton);
            case 'P'
                u(k) = sat(ctrl.Kp*e, p.Umax);
            case {'PI', 'PInoAW'}
                uRaw = ctrl.Kp*e + I;
                u(k) = sat(uRaw, p.Umax);
                blocked = strcmp(ctrl.type, 'PI') && ((uRaw > p.Umax && e > 0) || (uRaw < -p.Umax && e < 0));
                if ~blocked, I = I + (ctrl.Kp/ctrl.Ti)*e*DT; end
        end
        if t(k) < hold
            v(k+1) = 0; y(k+1) = y(k); continue;
        end
        d = distFun(t(k));
        v(k+1) = v(k) + DT*(p.Kv*(u(k) - d) - v(k))/p.tau;
        y(k+1) = y(k) + DT*v(k);
    end
    r(n) = refFun(t(n)); u(n) = u(n-1);
end

function x = sat(x, Umax)
    x = max(-Umax, min(Umax, x));
end

function m = metrics(t, y, r, t0, DT)
    i0 = round(t0/DT) + 1;
    rf = r(end); y0 = y(i0); A = rf - y0;
    yy = (y(i0:end) - y0)/A; tt = t(i0:end) - t0;
    i10 = find(yy >= 0.1, 1); i90 = find(yy >= 0.9, 1);
    if isempty(i10) || isempty(i90), m.tr = NaN; else, m.tr = tt(i90) - tt(i10); end
    out = find(abs(yy - 1) > 0.02);
    if isempty(out),            m.ts = 0;
    elseif out(end) == numel(tt), m.ts = NaN;
    else,                        m.ts = tt(out(end) + 1);
    end
    m.os  = max(0, (max(yy) - 1)*100);
    m.ess = (rf - y(end))*1000;
end
