function [tau] = pd_gravity_comp(qd_i, dqd_i, q, dq)

    % Controllore 1: PD + Compensazione della Gravità
    
    % Matrici dei coefficienti delle componenti delle azioni proporzionale e
    % derivativa
    Kp = 100 * eye(7);
    Kd = 20 * eye(7);

    % errore di configurazione ai giunti
    q_tilde = qd_i - q;
    dq_tilde = dqd_i - dq;
    
    % PD + Comp. Gravità
    tau = gravity_vec(q) + Kp * q_tilde + Kd * dq_tilde;

end