clear; clc;
%% 

data = readmatrix('kaskada.csv', 'Delimiter', ';', 'DecimalSeparator', ',');
data = data(:,3:end);

frekvence = 4000;
Ts = 1/frekvence;
t_full = (0:size(data,1)-1)' * Ts;

% Extrakce všech veličin z oříznutých dat
torque_system = data(:,2);      % Moment systému (vstup)    % Uvedená chyba (0.05)
motor_speed = data(:,4);        % Rychlost motoru
load_speed = data(:,5);         % Rychlost zátěže
torque_regulator = data(:,6);   % Moment určený regulátorem
motor_position = data(:,7);
load_position = data(:,8);

%% Pos graf
figure;
plot(t_full,load_position);
hold on;
line([0, 181], [1000, 1000], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5);
line([211, 250], [1000, 1000], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5,'HandleVisibility','off');
line([181, 211], [1500, 1500], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5,'HandleVisibility','off');
xline(181, 'r', 'LineWidth', 1.5);  %at x=5, red dashed line
xline(211, 'r', 'LineWidth', 1.5,'HandleVisibility','off');  %at x=5, red dashed line
%xline(4, 'r', 'LineWidth', 1.5,'HandleVisibility','off');  %at x=5, red dashed line
xlabel('čas [s]')
ylabel('Pozice zátěže')
title('Pozice zátěže při regulaci polohy regulátorem kaskádového zapojení na fyzickém systému')
xlim([0,250]);

%% Vib
figure;
hold on;
vibrations = abs(motor_speed - load_speed);
plot(t_full,vibrations);
hold off;
xlabel('čas [s]')
ylabel('Rozdíly rychlosti motoru a zátěže')
title('Pozice zátěže při regulaci polohy regulátorem kaskádového zapojení na fyzickém systému')