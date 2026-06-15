clear; clc;
%% 

data = readmatrix('PIvel.csv', 'Delimiter', ';', 'DecimalSeparator', ',');
data = data(:,3:end);

frekvence = 4000;
Ts = 1/frekvence;
t = (0:size(data,1)-1)' * Ts;

% Extrakce všech veličin z oříznutých dat
torque_system = data(:,2);      % Moment systému (vstup)
motor_speed = data(:,4);        % Rychlost motoru
load_speed = data(:,5);         % Rychlost zátěže
torque_regulator = data(:,6);   % Moment určený regulátorem

% Korekce offsetu momentu
u = torque_system - 0.1;

%% Graf rychlosti motoru

figure;
plot(t,motor_speed);
%xline(1, 'r', 'LineWidth', 1.5);  % at x=5, red dashed line
%xline(4, 'r', 'LineWidth', 1.5,'HandleVisibility','off');  %at x=5, red dashed line
%xline(15, 'r--', 'LineWidth', 1.5);  % at x=5, red dashed line
%xline(20, 'r--', 'LineWidth', 1.5,'HandleVisibility','off');  % at x=5, red dashed line
%line([0, 1], [0, 0], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5);
%line([1, 4], [10, 10], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5,'HandleVisibility','off');
%line([4, 39], [20, 20], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5,'HandleVisibility','off');
xlabel('čas [s]')
ylabel('rychlost motoru [m/s]')
title('Rychlost motoru při regulaci rychlosti PI regulátorem na fyzickém systému')
%% Graf vibrací
figure;
vibrations = abs(motor_speed - load_speed);
plot(t,vibrations);
hold off;
%% Graf zásahu při výskitu chyby
figure;
error_displayed = torque_system - torque_regulator;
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