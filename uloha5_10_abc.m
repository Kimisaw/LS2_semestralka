clear; clc; close all;
frekvence = 4000;

%% PI rychlost
T = readmatrix('../../REX/PI_rychlost.csv', 'Delimiter', ';', 'DecimalSeparator', ',');

moment_motoru = T(:,4);
rychlost_na_motoru = T(:,5);
rychlost_na_zatezi = T(:,6);
pozadovana_rychlost = T(:,7);
t = 0:1/frekvence:size(T,1)/frekvence-1/frekvence;
% x_l = [-inf inf];
x_l = [6.5 8];

% graf
figure('Name', 'PI regulátor rychlosti');
set(gcf, 'theme', 'light');

subplot(2,1,1);
plot(t, moment_motoru);
xlim(x_l);
xlabel('t [s]');
ylabel('T_m');
title('Vstup do motoru (výstup regulátoru)');
grid on;

subplot(2,1,2);
hold on;
plot(t, rychlost_na_motoru);
plot(t, rychlost_na_zatezi);
plot(t, pozadovana_rychlost);
xlim(x_l);
xlabel('t [s]');
ylabel('\omega [ot./s]');
title('Rychlost motoru a zátěže');
grid on;
legend({'rychlost motoru', 'rychlost zátěže', 'žádaná rychlost'}, 'Location','southeast');

% graf
x_l = [14.5 18];
figure('Name', 'PI regulátor (porucha)');
set(gcf, 'theme', 'light');

subplot(2,1,1);
plot(t, moment_motoru);
xlim(x_l);
xlabel('t [s]');
ylabel('T_m');
title('Vstup do motoru (porucha v 15. vteřině)');
grid on;

subplot(2,1,2);
hold on;
plot(t, rychlost_na_motoru);
plot(t, rychlost_na_zatezi);
plot(t, pozadovana_rychlost);
xlim(x_l);
xlabel('t [s]');
ylabel('\omega [ot./s]');
title('Rychlost motoru a zátěže');
grid on;
legend({'rychlost motoru', 'rychlost zátěže', 'žádaná rychlost'}, 'Location','northeast');

%% P+PI poloha
T = readmatrix('../../REX/P_PI_poloha.csv', 'Delimiter', ';', 'DecimalSeparator', ',');

moment_motoru = T(:,4);
rychlost_na_motoru = T(:,5);
rychlost_na_zatezi = T(:,6);
pozadovana_poloha = T(:,7);
t = 0:1/frekvence:size(T,1)/frekvence-1/frekvence;
x_l = [0 1];

% graf
figure('Name', 'P+PI regulátor polohy');
set(gcf, 'theme', 'light');

subplot(2,1,1);
plot(t, moment_motoru);
xlim(x_l);
xlabel('t [s]');
ylabel('T_m');
title('Vstup do motoru (výstup regulátoru)');
grid on;

subplot(2,1,2);
hold on;
plot(t, rychlost_na_motoru);
plot(t, rychlost_na_zatezi);
plot(t, pozadovana_poloha);
xlim(x_l);
xlabel('t [s]');
ylabel('\omega [ot./s]');
title('Rychlost motoru a zátěže & žádaná změna polohy');
grid on;
legend({'rychlost motoru', 'rychlost zátěže', 'žádaná změna polohy motoru'}, 'Location','northeast');

%% PID poloha
T = readmatrix('../../REX/PID_poloha.csv', 'Delimiter', ';', 'DecimalSeparator', ',');

moment_motoru = T(:,4);
rychlost_na_motoru = T(:,5);
rychlost_na_zatezi = T(:,6);
pozadovana_poloha = T(:,7);
t = 0:1/frekvence:size(T,1)/frekvence-1/frekvence;
x_l = [4.4 6];

% graf
figure('Name', 'PID regulátor polohy');
set(gcf, 'theme', 'light');

subplot(2,1,1);
plot(t, moment_motoru);
xlim(x_l);
xlabel('t [s]');
ylabel('T_m');
title('Vstup do motoru (výstup regulátoru)');
grid on;

subplot(2,1,2);
hold on;
plot(t, rychlost_na_motoru);
plot(t, rychlost_na_zatezi);
plot(t, pozadovana_poloha);
xlim(x_l);
xlabel('t [s]');
ylabel('\omega [ot./s]');
title('Rychlost motoru a zátěže & žádaná změna polohy');
grid on;
legend({'rychlost motoru', 'rychlost zátěže', 'žádaná změna polohy motoru'}, 'Location','northeast');
