function [Q, dQ, TAU] = controller(controllore, q, qd, dqd, ddqd)
    
    dT = 0.001;
    N = size(qd, 1);
    
    q0 = q;
    b0 = diag(inertia_mat(q0));   % inerzie iniziali dei 7 giunti

    dq = zeros(7, 1);
    
    Q = zeros(N, 7);
    dQ = zeros(N, 7);
    TAU = zeros(N, 7);

    for i = 1:N

        if i == 1 || mod(i, 100) == 0
            fprintf('Controller %s: %d / %d (%.0f%%)\n', controllore, i, N, 100*i/N);
        end
    
        % campione desiderato all'istante i-esimo
        qd_i   = qd(i, :)';
        dqd_i  = dqd(i, :)';
        ddqd_i = ddqd(i, :)';
        
        % controllore scelto
        if strcmpi(controllore, 'PD_CG')
            tau = pd_gravity_comp(qd_i, dqd_i, q, dq, b0);
    
        elseif strcmpi(controllore, 'DI')
            tau = inverse_dynamics(qd_i, dqd_i, ddqd_i, q, dq);
            
        end
    
        % dinamica del manipolatore
        ddq = direct_dynamics([tau; q; dq]);

        % salvataggio campione corrente
        Q(i, :) = q;
        dQ(i, :) = dq;
        TAU(i, :) = tau';
    
        % aggiornamenti (per feedback)
        dq = dq + ddq * dT;
        q = q + dq * dT;
     
    end

    if strcmpi(controllore, 'PD_CG')
        save('sim_PD_CG.mat', 'Q', 'dQ', 'TAU', 'qd', 'dqd', 'ddqd');
    else
        save('sim_DI.mat', 'Q', 'dQ', 'TAU', 'qd', 'dqd', 'ddqd');
    end

end