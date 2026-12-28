function [tau] = inverse_dynamics(qd_i, dqd_i, ddqd_i, q, dq)

    % Controllore 2: Dinamica Inversa

    % Matrici dei coefficienti delle componenti delle azioni proporzionale e
    % derivativa
    wn = 10;                      % pulsazione naturale target [rad/s]
    zeta = 1;                     % smorzamento critico (no sovraelongazione)
    Kp = wn^2 * eye(7);
    Kd = 2 * zeta * wn * eye(7);

    % errore di configurazione ai giunti
    q_tilde = qd_i - q;
    dq_tilde = dqd_i - dq;

    n_q_dq = centrifugal_coriolis_vec(q, dq) + friction_vec(dq) + gravity_vec(q);

    % Dinamica Inversa
    tau = n_q_dq + inertia_mat(q) * (Kp * q_tilde + Kd * dq_tilde + ddqd_i);

end