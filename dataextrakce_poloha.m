clear; clc;
%% 

data = readmatrix('PIDpos.csv', 'Delimiter', ';', 'DecimalSeparator', ',');

frekvence = 4000;
Ts = 1/frekvence;
t = (0:size(data,1)-1)' * Ts;

% Extrakce všech veličin z oříznutých dat
torque_system = data(:,4);      % Moment systému (vstup)
error_displayed = data(:,5);    % Uvedená chyba (0.05)
motor_speed = data(:,6);        % Rychlost motoru
load_speed = data(:,7);         % Rychlost zátěže
torque_regulator = data(:,8);   % Moment určený regulátorem
motor_position = data(:,9)-14900;
load_position = data(:,10)-14900;

% Korekce offsetu momentu
u = torque_system - 0.1;
%%
figure;
plot(t,load_position);
xline(25.6, 'r', 'LineWidth', 1.5);
xline(52, 'r', 'LineWidth', 1.5,'HandleVisibility','off');
line([0, 25.6], [25,25], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5);
line([25.6, 52], [26, 26], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5,'HandleVisibility','off');
line([52, 82], [27, 27], 'Color', 'g', 'LineStyle', '-', 'LineWidth', 1.5,'HandleVisibility','off');