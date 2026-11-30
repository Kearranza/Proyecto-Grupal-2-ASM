% Diseno del PID: sintonia IMC inicial, ganancias finales y analisis en z del lazo cerrado
L   = 0.14;     % s
tau = 0.047;    % s
Ts  = 0.02;     % s
Ks  = [2.8 15]; % |K| medio y maximo local (rpm/us)

% IMC/SIMC con tc = L y |K| = 3.5 (primera sintonia, oscilo en el banco)
tc = L;
Kc = tau / (3.5 * (tc + L));
Ti = min(tau, 4 * (tc + L));
fprintf('IMC: Kp = %.3f  Ki = %.2f\n', Kc, Kc / Ti);

% ganancias de los experimentos (IMC, final)
G = [0.05 1.0 0; 0.04 0.3 0.001];
z = tf('z', Ts);
a = exp(-Ts / tau);
for i = 1:2
    Kp = G(i,1); Ki = G(i,2); Kd = G(i,3);
    C = Kp + Ki * Ts * z / (z - 1) + Kd * (z - 1) / (Ts * z);   % rectangular + derivada hacia atras
    for K = Ks
        P = K * (1 - a) * z^-8 / (1 - a * z^-1);                % ZOH + retardo de 7 muestras
        Lz = minreal(C * P);
        T = feedback(Lz, 1);
        [Gm, Pm] = margin(Lz);
        fprintf('Kp=%.2f Ki=%.1f Kd=%.3f |K|=%4.1f  max|p|=%.3f  MF=%5.1f  MG=%5.1f dB\n', ...
            Kp, Ki, Kd, K, max(abs(pole(T))), Pm, 20*log10(Gm));
    end
end

figure; pzmap(T); grid on; title('Lazo cerrado final con |K| maximo');
figure; step(feedback(minreal(C * Ks(1) * (1 - a) * z^-8 / (1 - a * z^-1)), 1), 3); grid on;
title('Respuesta al escalon del lazo cerrado final (|K| medio)');
