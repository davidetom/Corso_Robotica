function plot_confronto_hw3(file_pd, file_di, dT)
%PLOT_CONFRONTO_HW3 Confronta direttamente i risultati di PD_CG e DI dai file .mat.
%   Uso:
%     plot_confronto_hw3()
%     plot_confronto_hw3('sim_PD_CG.mat', 'sim_DI.mat', 0.001)

    if nargin < 1 || isempty(file_pd), file_pd = 'sim_PD_CG.mat'; end
    if nargin < 2 || isempty(file_di), file_di = 'sim_DI.mat';    end
    if nargin < 3 || isempty(dT),      dT = 0.001;                end

    pd = load(file_pd);
    di = load(file_di);

    % Compatibilita' con nomi variabili salvate (Q/q, dQ/dq, TAU/tau)
    q_pd   = get_field(pd, 'Q',   'q');
    tau_pd = get_field(pd, 'TAU', 'tau');
    qd     = pd.qd;

    q_di   = get_field(di, 'Q',   'q');
    tau_di = get_field(di, 'TAU', 'tau');

    N = size(qd, 1);
    t = (0:N-1)' * dT;

    e_q_pd = qd - q_pd;
    e_q_di = qd - q_di;

    % Ricostruzione posizione End-Effector per entrambi i controllori e riferimento
    [xd, ~, ~] = trajectory();
    p_d  = xd(1:3, :)';
    p_pd = zeros(N, 3);
    p_di = zeros(N, 3);
    for i = 1:N
        [p_pd(i, :), ~, ~, ~] = direct_kin(q_pd(i, :)', 'ZYZ');
        [p_di(i, :), ~, ~, ~] = direct_kin(q_di(i, :)', 'ZYZ');
    end

    e_p_pd = vecnorm(p_d - p_pd, 2, 2);
    e_p_di = vecnorm(p_d - p_di, 2, 2);

    % --- Figura 1: Confronto norme errori (giunti e spazio operativo) ---
    figure('Name', 'Confronto PD+Gravita vs Dinamica Inversa - Norme Errori');

    subplot(2, 1, 1);
    plot(t, vecnorm(e_q_pd, 2, 2) * 1e3, 'LineWidth', 1.3); hold on;
    plot(t, vecnorm(e_q_di, 2, 2) * 1e3, 'LineWidth', 1.3);
    grid on; ylabel('||e_q||_2 [mrad]');
    title('Confronto norma errore di posizione ai giunti');
    legend('PD + Compensazione Gravita', 'Dinamica Inversa', 'Location', 'best');

    subplot(2, 1, 2);
    plot(t, e_p_pd * 1e3, 'LineWidth', 1.3); hold on;
    plot(t, e_p_di * 1e3, 'LineWidth', 1.3);
    grid on; xlabel('Tempo [s]'); ylabel('||e_p||_2 [mm]');
    title('Confronto norma errore di posizione End-Effector');
    legend('PD + Compensazione Gravita', 'Dinamica Inversa', 'Location', 'best');

    % --- Figura 2: Confronto errori ai singoli giunti ---
    figure('Name', 'Confronto Errori ai Singoli Giunti');
    for j = 1:7
        subplot(4, 2, j);
        plot(t, e_q_pd(:, j) * 1e3, 'LineWidth', 1.1); hold on;
        plot(t, e_q_di(:, j) * 1e3, 'LineWidth', 1.1);
        grid on;
        title(sprintf('e_{q,%d}', j));
        ylabel('mrad');
        if j >= 6, xlabel('Tempo [s]'); end
        if j == 1
            legend('PD + Gravita', 'Dinamica Inversa', 'Location', 'best');
        end
    end
    sgtitle('Confronto errore di inseguimento ai giunti (q_d - q)');

    % --- Figura 3: Confronto coppie di controllo ai singoli giunti ---
    figure('Name', 'Confronto Coppie di Controllo ai Giunti');
    for j = 1:7
        subplot(4, 2, j);
        plot(t, tau_pd(:, j), 'LineWidth', 1.1); hold on;
        plot(t, tau_di(:, j), '--', 'LineWidth', 1.1);
        grid on;
        title(sprintf('\\tau_%d', j));
        ylabel('Nm');
        if j >= 6, xlabel('Tempo [s]'); end
        if j == 1
            legend('PD + Gravita', 'Dinamica Inversa', 'Location', 'best');
        end
    end
    sgtitle('Confronto coppie di controllo ai giunti');

    % --- Tabella riassuntiva in Command Window ---
    fprintf('\n=== Confronto PD+Gravita vs Dinamica Inversa ===\n');
    fprintf('max ||e_q||_2 [mrad] : PD_CG = %8.3f | DI = %8.4f\n', ...
        max(vecnorm(e_q_pd, 2, 2)) * 1e3, max(vecnorm(e_q_di, 2, 2)) * 1e3);
    fprintf('max ||e_p||_2 [mm]   : PD_CG = %8.3f | DI = %8.4f\n', ...
        max(e_p_pd) * 1e3, max(e_p_di) * 1e3);
    fprintf('max |tau|     [Nm]   : PD_CG = %8.2f | DI = %8.2f\n\n', ...
        max(abs(tau_pd(:))), max(abs(tau_di(:))));
end

function val = get_field(s, primary, fallback)
    if isfield(s, primary)
        val = s.(primary);
    else
        val = s.(fallback);
    end
end
