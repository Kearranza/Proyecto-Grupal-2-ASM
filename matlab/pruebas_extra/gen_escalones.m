% Genera escalon1.csv, escalon2.csv, escalon3.csv sinteticos (banco de frenado)
% Planta: G(s) = K e^{-Ls}/(tau s + 1), escalon de u: 713 -> 733 us en t = 1 s
rng(1);
K = 2.8; tau = 0.047; L = 0.14; Ts = 0.02;
t = (0:Ts:4)';
u0 = 713; u1 = 733; w0 = 0;
sigma = [1.2 1.5 1.0];          % ruido de medicion por captura (rpm)
dw0   = [0 0.8 -0.5];           % offset distinto en cada captura

for k = 1:3
    u = u0 + (u1 - u0) * (t >= 1.0);
    sys = tf(K, [tau 1], 'IODelay', L);
    w = lsim(sys, u - u0, t) + w0 + dw0(k) + sigma(k) * randn(size(t));
    T = table(t, u, w, 'VariableNames', {'t_s', 'u_us', 'rpm'});
    writetable(T, sprintf('escalon%d.csv', k));
end
disp('CSV generados.');
