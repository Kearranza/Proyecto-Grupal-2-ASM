% Simulacion temporal del lazo discreto con saturacion del servo,
% anti-windup (back-calculation), cuantizacion y perturbacion de carga
Ts = 0.02; Tend = 8; N = round(Tend/Ts);
K = 2.8; tau = 0.047; nd = 8;
a = exp(-Ts/tau);
Kp = 0.04; Ki = 0.3; Kd = 0.001;
usat = 40;            % us, limite del servo respecto al punto de operacion
Kaw = 1/Kp;           % ganancia de back-calculation
ref = 40;             % rpm
dist_t = 5; dist_w = -15;   % perturbacion en la salida a t = 5 s

for aw = [false true]
    y = zeros(N,1); u = zeros(N,1); I = 0; e_prev = 0; ub = zeros(N,1);
    uhist = zeros(nd+1,1);
    for k = 2:N
        r = ref * (k*Ts >= 1);
        e = r - y(k-1);
        D = Kd*(e - e_prev)/Ts;
        v = Kp*e + I + D;
        u(k) = min(max(v, -usat), usat);
        if aw
            I = I + Ts*(Ki*e + Kaw*(u(k) - v));
        else
            I = I + Ts*Ki*e;
        end
        e_prev = e;
        uhist = [u(k); uhist(1:end-1)];
        d = dist_w * (k*Ts >= dist_t);      % escalon de perturbacion a la salida
        y(k) = a*y(k-1) + K*(1-a)*uhist(nd+1) + (1-a)*d;
        y(k) = round(y(k)*4)/4;             % cuantizacion 0.25 rpm
    end
    ys{aw+1} = y; us{aw+1} = u; %#ok<SAGROW>
end

t = (0:N-1)'*Ts;
figure;
subplot(2,1,1); plot(t, ys{1}, t, ys{2}); grid on; yline(ref, '--k');
legend('sin anti-windup', 'con anti-windup', 'ref'); ylabel('\omega (rpm)');
title('Respuesta con saturacion de actuador');
subplot(2,1,2); plot(t, us{1}, t, us{2}); grid on; yline([-usat usat], '--k');
ylabel('\Delta u (\mus)'); xlabel('t (s)');

fprintf('Sobreimpulso sin AW: %.1f %%\n', 100*(max(ys{1})-ref)/ref);
fprintf('Sobreimpulso con AW: %.1f %%\n', 100*(max(ys{2})-ref)/ref);
