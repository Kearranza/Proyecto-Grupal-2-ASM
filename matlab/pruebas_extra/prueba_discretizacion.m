% Comparacion de discretizaciones del controlador y de la planta
Ts = 0.02; z = tf('z', Ts); s = tf('s');
K = 2.8; tau = 0.047; L = 0.14;
Kp = 0.04; Ki = 0.3; Kd = 0.001;

% Planta continua con retardo y su equivalente ZOH
Gs = K/(tau*s + 1);
Gs.IODelay = L;
Gz_zoh = c2d(Gs, Ts, 'zoh');
a = exp(-Ts/tau);
Gz_man = K*(1-a)*z^-8/(1 - a*z^-1);      % formula usada en el proyecto

tt = (0:Ts:3)';
dif = max(abs(step(Gz_zoh, tt) - step(Gz_man, tt)));
fprintf('Max diferencia en escalon, ZOH vs formula manual: %.2e\n', dif);

% Controladores: rectangular, trapezoidal y Tustin
Cc    = Kp + Ki/s + Kd*s/(0.1*Kd*s + 1);   % continuo, derivada filtrada
C_rec = Kp + Ki*Ts*z/(z-1) + Kd*(z-1)/(Ts*z);
C_trp = Kp + Ki*Ts/2*(z+1)/(z-1) + Kd*(z-1)/(Ts*z);
C_tus = c2d(Cc, Ts, 'tustin');

nombres = {'rectangular', 'trapezoidal', 'tustin'};
Cs = {C_rec, C_trp, C_tus};
fprintf('\n%-12s %-9s %-8s %-8s\n', 'Metodo', 'max|p|', 'MF', 'MG dB');
figure; hold on; grid on;
for i = 1:3
    Lz = minreal(Cs{i} * Gz_man);
    T = feedback(Lz, 1);
    [Gm, Pm] = margin(Lz);
    fprintf('%-12s %-9.3f %-8.1f %-8.1f\n', nombres{i}, max(abs(pole(T))), Pm, 20*log10(Gm));
    step(T, 3);
end
legend(nombres); title('Escalon del lazo cerrado segun discretizacion');

figure; bode(Gs*Cc, 'k--', C_rec*Gz_man, C_trp*Gz_man, C_tus*Gz_man);
legend('continuo', nombres{:}); grid on;
title('Lazo abierto: continuo vs discreto');
