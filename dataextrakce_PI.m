clear; clc;
%% 

data = readmatrix('PIdata.csv', 'Delimiter', ';', 'DecimalSeparator', ',');

frekvence = 4000;
Ts = 1/frekvence;
t_full = (0:size(data,1)-1)' * Ts;

% Nejprve extrahujeme pouze rychlost motoru pro nalezení indexu
motor_speed_full = data(:,6);

% Najdi první index, kde je rychlost motoru <= 0
start_idx = find(motor_speed_full <= 0, 1, 'first');

if isempty(start_idx)
    start_idx = 1;
    fprintf('Rychlost motoru nikdy neklesla pod 0, použito od začátku.\n');
else
    fprintf('První výskyt rychlosti <= 0: vzorek %d (čas %.4f s)\n', start_idx, t_full(start_idx));
end

% Oříznutí celého data objectu od start_idx do konce
data_trimmed = data(start_idx:end, :);
t = t_full(start_idx:end) - t_full(start_idx);

% Extrakce všech veličin z oříznutých dat
torque_system = data_trimmed(:,4);      % Moment systému (vstup)
error_displayed = data_trimmed(:,5);    % Uvedená chyba (0.05)
motor_speed = data_trimmed(:,6);        % Rychlost motoru
load_speed = data_trimmed(:,7);         % Rychlost zátěže
torque_regulator = data_trimmed(:,8);   % Moment určený regulátorem

% Korekce offsetu momentu
u = torque_system - 0.1;

%% Graf rychlosti motoru

figure;
plot(t,motor_speed);
xline(1, 'r', 'LineWidth', 1.5);  % at x=5, red dashed line
xline(4, 'r', 'LineWidth', 1.5,'HandleVisibility','off');  %at x=5, red dashed line
xline(15, 'r--', 'LineWidth', 1.5);  % at x=5, red dashed line
xline(20, 'r--', 'LineWidth', 1.5,'HandleVisibility','off');  % at x=5, red dashed line
line([0, 1], [0, 0], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5);
line([1, 4], [10, 10], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5,'HandleVisibility','off');
line([4, 39], [20, 20], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5,'HandleVisibility','off');
xlabel('čas [s]')
ylabel('rychlost motoru [m/s]')
title('Rychlost motoru při regulaci rychlosti PI regulátorem na fyzickém systému')
%% Graf rozdílu rychlostí
figure;
plot(t,motor_speed);
hold on;
plot(t,load_speed);
xlabel('čas [s]');
ylabel('rychlost tělesa [m/s]');
title('Porovnání rychlostí zátěže a motoru.');
hold off;
%% Graf vibrací
figure;
vibrations = abs(motor_speed - load_speed);
plot(t,vibrations);
hold off;
%% Graf zásahu při výskitu chyby
figure;
plot(t,error_displayed);
hold on;
plot(t,torque_system);
hold on;
plot(t,torque_regulator);
legend('Uvedená chyba','Celkový moment motoru','Moment uvedený regulátorem')
hold off;
title('Regulace chyby momentu motoru')
xlabel('čas [s]')
ylabel('moment')