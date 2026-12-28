function plot_results_hw3(controllore, xd, qd, dqd, q, dq, tau, qMinDH, qMaxDH, dT)
%PLOT_RESULTS_HW3 Genera i grafici significativi per un controllore dell'HW3.
%   Uso (da MAIN_homework3 o da Command Window caricando sim_PD_CG.mat / sim_DI.mat):
%     plot_results_hw3(controllore, xd, qd, dqd, q, dq, tau, qMinDH, qMaxDH, dT)

    if nargin < 10 || isempty(dT)
        dT = 0.001;
    end

    N = size(q, 1);
    t = (0:N-1)' * dT;
    tag_win = upper(controllore);
    if strcmpi(controllore, 'PD_CG')
        tag = 'PD + Gravità';
    elseif strcmpi(controllore, 'DI')
        tag = 'Dinamica Inversa';
    else
        tag = strrep(upper(controllore), '_', ' ');
    end
    joint_labels = {'q_1', 'q_2', 'q_3', 'q_4', 'q_5', 'q_6', 'q_7'};

    % Errori nello spazio dei giunti
    e_q  = qd - q;
    e_dq = dqd - dq;

    % Ricostruzione posa effettiva nello spazio operativo (cinematica diretta)
    x = zeros(N, 6);
    for i = 1:N
        [p, phi, ~, ~] = direct_kin(q(i, :)', 'ZYZ');
        x(i, :) = [p; phi]';
    end

    xd_t  = xd';
    e_pos = xd_t(:, 1:3) - x(:, 1:3);
    e_ori = atan2(sin(xd_t(:, 4:6) - x(:, 4:6)), cos(xd_t(:, 4:6) - x(:, 4:6)));

    % --- Figura 1: Inseguimento posizioni ai giunti e verifica limiti ---
    figure('Name', sprintf('[%s] Spazio dei Giunti - Inseguimento e Limiti', tag_win));
    for j = 1:7
        subplot(4, 2, j);
        plot(t, q(:, j),  'b',   'LineWidth', 1.2); hold on;
        plot(t, qd(:, j), 'k--', 'LineWidth', 1.0);
        yline(qMinDH(j), 'r:', 'LineWidth', 1.0);
        yline(qMaxDH(j), 'r:', 'LineWidth', 1.0);
        grid on;
        title(sprintf('Giunto %d', j));
        ylabel('rad');
        if j >= 6
            xlabel('Tempo [s]');
        end
        if j == 1
            legend('q', 'q_d', 'Limiti', 'Location', 'best');
        end
    end
    sgtitle(sprintf('Inseguimento ai giunti e limiti — %s', tag));

    % --- Figura 2: Errori di posizione e velocita' nello spazio dei giunti ---
    figure('Name', sprintf('[%s] Spazio dei Giunti - Errori di Inseguimento', tag_win));

    subplot(3, 1, 1);
    plot(t, e_q, 'LineWidth', 1.1);
    grid on; ylabel('e_q [rad]');
    title(sprintf('Errore di posizione ai giunti (q_d - q) — %s', tag));
    legend(joint_labels, 'Location', 'bestoutside');

    subplot(3, 1, 2);
    plot(t, e_dq, 'LineWidth', 1.1);
    grid on; ylabel('e_{dq} [rad/s]');
    title('Errore di velocita ai giunti (dq_d - dq)');
    legend(joint_labels, 'Location', 'bestoutside');

    subplot(3, 1, 3);
    plot(t, vecnorm(e_q, 2, 2), 'b', 'LineWidth', 1.3);
    grid on; xlabel('Tempo [s]'); ylabel('||e_q||_2 [rad]');
    title('Norma euclidea dell''errore di posizione ai giunti');

    % --- Figura 3: Coppie di controllo (separate tra braccio 1-4 e polso 5-7) ---
    figure('Name', sprintf('[%s] Coppie di Controllo ai Giunti', tag_win));

    subplot(2, 1, 1);
    plot(t, tau(:, 1:4), 'LineWidth', 1.2);
    grid on; ylabel('\tau [Nm]');
    title(sprintf('Coppie ai giunti 1-4 (spalla e gomito) — %s', tag));
    legend('\tau_1', '\tau_2', '\tau_3', '\tau_4', 'Location', 'bestoutside');

    subplot(2, 1, 2);
    plot(t, tau(:, 5:7), 'LineWidth', 1.2);
    grid on; xlabel('Tempo [s]'); ylabel('\tau [Nm]');
    title('Coppie ai giunti 5-7 (polso)');
    legend('\tau_5', '\tau_6', '\tau_7', 'Location', 'bestoutside');

    % --- Figura 4: Spazio Operativo - Posizione, Orientamento ed Errori ---
    figure('Name', sprintf('[%s] Spazio Operativo - Posa ed Errori', tag_win));

    subplot(3, 1, 1);
    plot(t, x(:, 1:3), 'LineWidth', 1.2); hold on;
    plot(t, xd_t(:, 1:3), '--', 'LineWidth', 1.0);
    grid on; ylabel('Posizione [m]');
    title(sprintf('Posizione End-Effector (continua: effettiva, tratteggiata: desiderata) — %s', tag));
    legend('x', 'y', 'z', 'x_d', 'y_d', 'z_d', 'Location', 'bestoutside');

    subplot(3, 1, 2);
    plot(t, unwrap(x(:, 4:6), [], 1), 'LineWidth', 1.2); hold on;
    plot(t, xd_t(:, 4:6), '--', 'LineWidth', 1.0);
    grid on; ylabel('Angoli ZYZ [rad]');
    title('Orientamento End-Effector (continua: effettiva, tratteggiata: desiderata)');
    legend('\gamma', '\theta', '\psi', '\gamma_d', '\theta_d', '\psi_d', 'Location', 'bestoutside');

    subplot(3, 1, 3);
    yyaxis left;
    plot(t, e_pos, 'LineWidth', 1.0);
    ylabel('Errore pos [m]');
    yyaxis right;
    plot(t, e_ori, '--', 'LineWidth', 1.0);
    ylabel('Errore ori [rad]');
    grid on; xlabel('Tempo [s]');
    title('Errori di inseguimento in spazio operativo');
    legend('e_x', 'e_y', 'e_z', 'e_\gamma', 'e_\theta', 'e_\psi', 'Location', 'bestoutside');

    % --- Figura 5: Traiettoria 3D dell'End-Effector ---
    figure('Name', sprintf('[%s] Traiettoria 3D End-Effector', tag_win));
    plot3(xd_t(:, 1), xd_t(:, 2), xd_t(:, 3), '--', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.2); hold on;
    plot3(x(1:1001, 1),    x(1:1001, 2),    x(1:1001, 3),    'Color', [0.00 0.45 0.74], 'LineWidth', 1.8);
    plot3(x(1001:5001, 1), x(1001:5001, 2), x(1001:5001, 3), 'Color', [0.47 0.67 0.19], 'LineWidth', 1.8);
    plot3(x(5001:6501, 1), x(5001:6501, 2), x(5001:6501, 3), 'Color', [0.85 0.33 0.10], 'LineWidth', 1.8);
    plot3(x(6501:8001, 1), x(6501:8001, 2), x(6501:8001, 3), 'Color', [0.49 0.18 0.56], 'LineWidth', 1.8);
    plot3(x(8001:end, 1),  x(8001:end, 2),  x(8001:end, 3),  'Color', [0.30 0.75 0.93], 'LineWidth', 1.8);

    plot3(xd_t(1, 1),    xd_t(1, 2),    xd_t(1, 3),    'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 7);
    plot3(xd_t(1001, 1), xd_t(1001, 2), xd_t(1001, 3), 'gs', 'MarkerFaceColor', 'g', 'MarkerSize', 7);
    plot3(xd_t(6501, 1), xd_t(6501, 2), xd_t(6501, 3), 'r^', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
    plot3(xd_t(8001, 1), xd_t(8001, 2), xd_t(8001, 3), 'md', 'MarkerFaceColor', 'm', 'MarkerSize', 8);

    grid on; axis equal;
    xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
    title(sprintf('Traiettoria 3D End-Effector — %s', tag));
    legend('Desiderata x_d', '1: Iniziale \rightarrow Pre-saluto', '2-6: Saluto', ...
           '7: Pre-saluto \rightarrow Cappello', '8: Cappello \rightarrow Testa', ...
           '9: Testa \rightarrow Iniziale', ...
           'p_0 (iniziale)', 'p_{pre} (saluto)', 'p_{hat} (presa)', 'p_{d,hat} (rilascio)', ...
           'Location', 'bestoutside');
    view(130, 22);

    % --- Riepilogo metriche principali in Command Window ---
    within_limits = all(q >= qMinDH' & q <= qMaxDH', 1);
    fprintf('\n=== Riepilogo prestazioni controllore %s ===\n', tag);
    fprintf('Giunti nei limiti: %d / 7\n', sum(within_limits));
    fprintf('max |e_q|   [mrad] : %s\n', sprintf('%7.3f ', max(abs(e_q)) * 1e3));
    fprintf('RMS |e_q|   [mrad] : %s\n', sprintf('%7.3f ', sqrt(mean(e_q.^2, 1)) * 1e3));
    fprintf('max |e_dq| [rad/s] : %s\n', sprintf('%7.4f ', max(abs(e_dq))));
    fprintf('max |tau|    [Nm]  : %s\n', sprintf('%7.2f ', max(abs(tau))));
    fprintf('max ||e_p||  [mm]  : %.4f mm\n', max(vecnorm(e_pos, 2, 2)) * 1e3);
    fprintf('max ||e_phi||[mrad]: %.4f mrad\n\n', max(vecnorm(e_ori, 2, 2)) * 1e3);
end
