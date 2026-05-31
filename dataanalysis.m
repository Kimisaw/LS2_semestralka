clear;
clc;

data = readmatrix('mereni.csv');

% Extrakce sloupců
frekvence = 4000;
t = 0:1/frekvence:size(data,1)/frekvence-1/frekvence;
u = data(:,4)-0.1;   % torque
y = detrend(data(:,5));   % rychlost motoru

Ts = t(2) - t(1);

% Create iddata object
data_iddata = iddata(y, u, Ts);

cutoff_rad = 600;  % rad/s         % vzorkovací frekvence

% Převod na Hz pro návrh filtru
cutoff_hz = cutoff_rad / (2*pi);  % ≈ 95.5 Hz

% Vytvoř dolní propust (propustí 0-600 rad/s, potlačí vyšší)
[bf, af] = butter(4, cutoff_hz / (frekvence/2), 'low');

% Převeď na diskrétní LTI model (se stejným Ts jako data)
Weight = tf(bf, af, Ts);

tfestOpt = tfestOptions('WeightingFilter',Weight);
P1d = tfest(data_iddata,4,3,'Ts',Ts,'InputDelay', 2,tfestOpt);
compare(data_iddata, P1d)

dsys = zpk(P1d);
disp('Diskretni nuly:')
for dz = dsys.Z{1,1}
    disp(dz)
end

P1d_ss = ss(P1d);
P1c_ss = d2c(P1d_ss, 'zoh');
P1c = zpk(P1c_ss);
sys = zpk(P1c);

disp("Nuly:");
for z = sys.Z{1, 1}
    disp(z)
end


disp("Póly:");
for p = sys.P{1, 1}
    disp(p)
end

%% Compare test

compare(P1d,data_iddata)
