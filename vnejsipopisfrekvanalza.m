syms s phi_m phi_l omega_m omega_l k b T_m T_l I_m I_l

z1 = phi_m - phi_l;
z2 = omega_m;
z3 = omega_l;

A = [0 1 -1; -k/I_m -b/I_m b/I_m; k/I_l b/I_l -b/I_l];
B = [0 0; 1/I_m 0; 0 1/I_l];
C = [0 1 0; 0 0 1];
D = 0;

I = eye(size(A));
G_sym =  C * inv(s*I - A) * B + D;

% Simplify
G_sym = simplify(G_sym);

% Display as a rational function
pretty(G_sym)

%% Konverze na specificke prechod fce


%Torque motoru na rychlost motoru:
param_names = [I_m, I_l, k, b];
params = [1, 3, 3, 0.06];

valprep_p1 = subs(G_sym(1,1), param_names, params);
valprep_p2 = subs(G_sym(1,2), param_names, params);

[num1,den1] = numden(valprep_p1);
[num2,den2] = numden(valprep_p2);

num1 = sym2poly(num1);
den1 = sym2poly(den1);
num2 = sym2poly(num2);
den2 = sym2poly(den2);

P1 = tf(num1, den1);
P2 = tf(num2,den2);
%% Přechod P1
step(P1)
grid on;

%% Přechod P2
step(P2)
grid on;

%% Frek P1
bode(P1)
grid on
%% Frek P2
bode(P2)
grid on
%% Both
bode(P1,P2)
