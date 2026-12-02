% Barrido de robustez del lazo cerrado discreto: K, L y tau perturbados
Ts = 0.02; z = tf('z', Ts);
G = [0.05 1.0 0; 0.04 0.3 0.001];
K0 = 2.8; tau0 = 0.047; L0 = 0.14;
Ks   = [0.5 1 2 5.4] * K0;         % hasta ~|K| maximo local (15)
Lfac = [0.8 1 1.2 1.5];
tfac = [0.7 1 1.3];

fprintf('%-4s %-6s %-6s %-6s %-9s %-8s %-8s\n', 'G#', 'K', 'L', 'tau', 'max|p|', 'MF', 'MG dB');
res = [];
for i = 1:2
    C = G(i,1) + G(i,2)*Ts*z/(z-1) + G(i,3)*(z-1)/(Ts*z);
    for K = Ks
        for lf = Lfac
            for tf_ = tfac
                a = exp(-Ts/(tau0*tf_));
                n = max(1, round(lf*L0/Ts) + 1);
                P = K*(1-a)*z^-n/(1 - a*z^-1);
                Lz = minreal(C*P);
                T = feedback(Lz, 1);
                mp = max(abs(pole(T)));
                [Gm, Pm] = margin(Lz);
                res(end+1,:) = [i K lf*L0 tau0*tf_ mp Pm 20*log10(Gm)]; %#ok<AGROW>
                fprintf('%-4d %-6.1f %-6.3f %-6.3f %-9.3f %-8.1f %-8.1f\n', res(end,:));
            end
        end
    end
end

inest = res(res(:,5) >= 1, :);
fprintf('\nCasos inestables: %d de %d\n', size(inest,1), size(res,1));

figure; hold on; grid on;
for i = 1:2
    r = res(res(:,1) == i, :);
    plot(r(:,2), r(:,5), 'o');
end
yline(1, '--r'); xlabel('|K| (rpm/us)'); ylabel('max|p|');
legend('Exp 1 (IMC)', 'Exp 2 (final)', 'limite estabilidad');
title('Radio espectral del lazo cerrado vs |K|');
