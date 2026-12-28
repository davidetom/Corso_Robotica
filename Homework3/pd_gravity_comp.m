function [tau] = pd_gravity_comp(qd_i, dqd_i, q, dq, b0)

    % Controllore 1: PD + Compensazione della Gravità
    
    % Matrici dei coefficienti delle componenti delle azioni proporzionale e
    % derivativa
    wn = 100;                      % pulsazione naturale target [rad/s]
    zeta = 1;                     % smorzamento critico (no sovraelongazione)
    Kp = diag(wn^2 * b0);
    Kd = diag(2 * zeta * wn * b0);

    % errore di configurazione ai giunti
    q_tilde = qd_i - q;
    dq_tilde = dqd_i - dq;
    
    % PD + Comp. Gravità
    tau = gravity_vec(q) + Kp * q_tilde + Kd * dq_tilde;

end