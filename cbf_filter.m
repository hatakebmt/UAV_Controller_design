function u_safe = cbf_filter(u_des, p, v, radars, pars)
% u_des : [ax_des; ay_des]  (WORLD)
% p,v   : [x;y], [vx;vy]    (WORLD)
% radars: [xc yc r; ...]    (WORLD). Cho "r_safe" thì hãy cộng vào r trước khi truyền vào.
% pars  : struct: w, zeta, h_act, a_max, Q(2x2), rho

w     = pars.w;     zeta  = pars.zeta;
h_act = pars.h_act; amax  = pars.a_max;
Q     = pars.Q;     rho   = pars.rho;

A = []; b = [];

for i = 1:size(radars,1)
    ci = radars(i,1:2).'; ri = radars(i,3);
    c  = p - ci;     d = norm(c);
    if d < 1e-6, continue; end
    n  = c/d;                              % pháp tuyến hướng ra ngoài
    h  = d - ri;                           % >0 là an toàn
    if h > h_act, continue; end            % chỉ kích hoạt khi đủ gần

    % v_perp^2 / d
    I2 = eye(2);
    v_perp2_over_d = (v.' * (I2 - n*n.') * v) / d;

    % HOCBF: n'*u >= rhs
    rhs = - v_perp2_over_d - 2*zeta*w*(n.'*v) - (w^2)*h;

    A   = [A; -n.'];                       % -n'*u <= -rhs
    b   = [b; -rhs];
end

% QP trên biến [u; delta], với delta >= 0
H = blkdiag(Q, 2*rho);
f = [-Q*u_des; 0];

lb = [-amax; -amax; 0];
ub = [ amax;  amax; inf];

if isempty(A)
    u = max(min(u_des, amax), -amax);      % không có rào -> chỉ cắt theo amax
else
    Aqp = [A, -ones(size(A,1),1)];
    bqp = b;
    try
        x = quadprog(H, f, Aqp, bqp, [], [], lb, ub, [], ...
                     optimoptions('quadprog','Display','off'));
        u = x(1:2);
    catch
        u = max(min(u_des, amax), -amax);  % fallback nếu solver lỗi
    end
end

u_safe = u;
end
