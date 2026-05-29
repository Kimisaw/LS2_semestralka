clear;
clc;

% Načtení s explicitním nastavením
opts = detectImportOptions('mereni.csv');
opts = setvaropts(opts, 1:2, 'Type', 'string');  % datum a čas jako string
opts = setvaropts(opts, 3:7, 'Type', 'double');  % zbytek jako čísla
data = readtable('mereni.csv', opts);

% Extrakce sloupců
t = data{:, 3};   % čas
u = data{:, 4};   % torque
y = data{:, 5};   % rychlost motoru

t = t - t(1);
Ts = t(2) - t(1);

% Identifikace
data_iddata = iddata(y, u, Ts);
model_arx = arx(data_iddata, [2 3 2]);
P1d = tf(model_arx);

% Porovnání pomocí compare (správně zpracuje zpoždění)
compare(data_iddata, model_arx);

%% 
% Najděte místo, kde torque skáče z 0 na 0.2
idx = find(u > 0, 1);
fprintf('První skok torque na indexu: %d\n', idx);

% Zobrazte okolí skoku (50 vzorků před a 50 po)
range = max(1, idx-50):min(length(y), idx+50);
figure;
subplot(2,1,1);
plot(range, u(range), 'r-');
ylabel('Torque');
subplot(2,1,2);
plot(range, y(range), 'b-');
ylabel('Rychlost');
