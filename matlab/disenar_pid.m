% Diseno del PID: sintonia IMC sobre el modelo FOPDT, discretizacion y polos/ceros del lazo cerrado
% Modelo local identificado (actualizar K, L y tau con identificar.m)
K   = -3.5;     % rpm/us
L   = 0.14;     % s
tau = 0.05;     % s
Ts  = 0.02;     % s

s = tf('s');
G = tf(K, [tau 1], 'InputDelay', L);

% IMC/SIMC para FOPDT: tc = L (compromiso entre rapidez y robustez)
tc = L;
Kc = tau / (abs(K) * (tc + L));
Ti = min(tau, 4 * (tc + L));
Kp = Kc;
Ki = Kc / Ti;
Kd = 0;
fprintf('Kp = %.4f us/rpm   Ki = %.4f us/(rpm s)   Kd = %.4f\n', Kp, Ki, Kd);

% el error se define e = w - ref (mas velocidad -> mas freno), por eso el lazo usa -G
C  = pid(Kp, Ki, Kd);
Cd = c2d(C, Ts, 'tustin');
Gd = c2d(-G, Ts, 'zoh');            % el retardo queda como z^-7

Lz = Cd * Gd;
T  = feedback(Lz, 1);

fprintf('\nControlador discreto (Tustin):\n'); Cd
[Gm, Pm, Wcg, Wcp] = margin(Lz);
fprintf('Margen de ganancia = %.2f dB   margen de fase = %.1f grados\n', 20*log10(Gm), Pm);

figure; pzmap(T); grid on; title('Polos y ceros del lazo cerrado (z)');
figure; pzmap(Cd); grid on; title('Polos y ceros del controlador (z)');
figure; step(T, 2); grid on; title('Respuesta al escalon del lazo cerrado (modelo)');
figure; margin(Lz); grid on;

% comparacion de discretizaciones (punto extra)
Ce = c2d(C, Ts, 'zoh');
Te = feedback(Ce * Gd, 1);
figure; step(T, Te, 2); grid on; legend('Tustin', 'Euler (ZOH)'); title('Comparacion de discretizaciones');

polos_lc = pole(T)
