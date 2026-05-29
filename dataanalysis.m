% Load data
data = readmatrix('mereni.csv');

%% Identifikace

% Předpoklad: y(t) + a1*y(t-1) = b1*u(t-3)  (zpoždění 2 + 1 = 3)
% Sestavte rovnici: y(t) = -a1*y(t-1) + b1*u(t-3)

y = data(:,5);  % rychlost motoru
u = data(:,4);  % moment
t = data(:,3);
Ts = t(2)-t(1);      % vzorkování

% Zpoždění 2 vzorky
% y(t) závisí na y(t-1), u(t-2), u(t-3)

% Od t=4 do konce (aby t-3 existovalo)
y_reg = y(4:end);           % y(t)
y_lag1 = y(3:end-1);        % y(t-1)
u_lag2 = u(2:end-2);        % u(t-2)
u_lag3 = u(1:end-3);        % u(t-3)

% Matice regresorů
Phi = [-y_lag1, u_lag2, u_lag3];

% Odhad
theta = Phi \ y_reg;

a1 = theta(1);
b0 = theta(2);
b1 = theta(3);

% Diskrétní přenos se zpožděním 2
% G(z) = z^(-2) * (b0*z + b1) / (z + a1)
num = [b0, b1];
den = [1, a1];
Gz = tf(num, den, Ts, 'InputDelay', 2)