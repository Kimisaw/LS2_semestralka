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
%% Přechod
