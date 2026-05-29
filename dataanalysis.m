% Načtení dat
data = readmatrix('mereni.csv');
y = data(:,5);  % rychlost motoru (výstup)
u = data(:,4);  % moment motoru (vstup)
t = data(:,3);  % čas

% Vzorkovací perioda
Ts = t(2) - t(1);
fs = 1/Ts;

% --------------------------------------------------------
% 1. PŘEDFILTRACE DAT (odstranění šumu)
% --------------------------------------------------------
f_cutoff = 20;  % mezní frekvence (Hz)
[b_filt, a_filt] = butter(4, f_cutoff/(fs/2), 'low');
y_filt = filter(b_filt, a_filt, y);
u_filt = filter(b_filt, a_filt, u);

% Odstranění přechodového jevu
n_settle = 100;
y_filt = y_filt(n_settle+1:end);
u_filt = u_filt(n_settle+1:end);

% --------------------------------------------------------
% 2. STRUKTURA MODELU (1 pól, 1 nula, zpoždění 2)
%    y(t) = -a1*y(t-1) + b0*u(t-2) + b1*u(t-3)
% --------------------------------------------------------
y_reg = y_filt(4:end);
y_lag1 = y_filt(3:end-1);
u_lag2 = u_filt(2:end-2);
u_lag3 = u_filt(1:end-3);

Phi = [-y_lag1, u_lag2, u_lag3];

% --------------------------------------------------------
% 3. ODHAD PARAMETRŮ (filtrované nejmenší čtverce)
% --------------------------------------------------------
theta = Phi \ y_reg;

a1 = theta(1);
b0 = theta(2);
b1 = theta(3);

% --------------------------------------------------------
% 4. DISKRÉTNÍ PŘENOS
% --------------------------------------------------------
num = [b0, b1];
den = [1, a1];
P1d = tf(num, den, Ts, 'InputDelay', 2);

% --------------------------------------------------------
% 5. VÝSLEDEK
% --------------------------------------------------------
disp('Identifikovaný diskrétní přenos P1d:');
P1d

% --------------------------------------------------------
% 6. FREKVENČNÍ CHARAKTERISTIKA PRO POROVNÁNÍ S TEORIÍ
% --------------------------------------------------------
figure;
bode(P1d);
grid on;
title('Frekvenční charakteristika P1d (moment motoru → rychlost motoru)');