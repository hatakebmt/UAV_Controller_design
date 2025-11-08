%% Implicit vs. Explicit solution for a parametric QP (scalar u, x in R^2)
% J(u;x) = 0.5*h*u^2 + (F*x + f0)*u
% s.t.    Umin(x) <= u <= Umax(x),      Umin(x)=b0 + b'*x,   Umax(x)=a0 + a'*x
% Explicit solution: u*(x) = min{ Umax(x), max{ Umin(x), u0(x) } },  u0(x)=-(F*x+f0)/h
% Implicit solution: solve the QP with quadprog for each x, then compare.

clear; clc; close all;

%% ---- Parameters (same for both solvers) --------------------------------
h  = 2.0;               % H = [h] > 0
F  = [1.20, -0.80];     % 1x2
f0 = 0.0;

a0 =  0.60;  a = [-0.10;  0.25];   % Umax(x)
b0 = -0.50;  b = [ 0.30; -0.20];   % Umin(x)

% Unconstrained minimizer u0(x) = -(F*x+f0)/h
u0_fun   = @(x) -(F*x + f0)/h;
Umin_fun = @(x) b0 + b.'*x;
Umax_fun = @(x) a0 + a.'*x;

% Explicit law
u_exp = @(x) min(Umax_fun(x), max(Umin_fun(x), u0_fun(x)));

%% ---- Sampling points in x-space ----------------------------------------
x1_lim = [-3, 3];  x2_lim = [-3, 3];
nx = 121; ny = 121;
x1v = linspace(x1_lim(1), x1_lim(2), nx);
x2v = linspace(x2_lim(1), x2_lim(2), ny);
[X1, X2] = meshgrid(x1v, x2v);

% Feasibility of bounds: Umin(x) <= Umax(x)
Umin = b0 + b(1)*X1 + b(2)*X2;
Umax = a0 + a(1)*X1 + a(2)*X2;
FEA  = Umin <= Umax;

%% ---- Implicit solution with quadprog (per x) ---------------------------
H = h;    % scalar
opts = optimoptions('quadprog','Display','off');

U_impl = nan(size(X1));
U_expl = nan(size(X1));

for i = 1:numel(X1)
    x = [X1(i); X2(i)];
    if ~FEA(i)
        continue; % infeasible (empty interval)
    end
    f = (F*x + f0);               % linear term
    lb = Umin_fun(x);             % state-dependent bounds
    ub = Umax_fun(x);

    % IMPlicit (solver)
    [u_sol,~,exitflag] = quadprog(H, f, [],[],[],[], lb, ub, [], opts);
    if exitflag <= 0
        U_impl(i) = NaN;
    else
        U_impl(i) = u_sol;
    end

    % EXplicit (closed-form)
    U_expl(i) = u_exp(x);
end

%% ---- Compare ------------------------------------------------------------
diffU = U_impl - U_expl;
maxAbsErr = max(abs(diffU(~isnan(diffU))), [], 'all');

fprintf('Max |u_impl - u_expl| over feasible grid = %.3e\n', maxAbsErr);

%% ---- Plots --------------------------------------------------------------
figure('Color','w'); 
subplot(1,3,1); imagesc(x1v, x2v, U_impl); axis xy; colorbar;
title('u_{implicit}(x) by quadprog'); xlabel('x_1'); ylabel('x_2');

subplot(1,3,2); imagesc(x1v, x2v, U_expl); axis xy; colorbar;
title('u_{explicit}(x) (closed-form)'); xlabel('x_1'); ylabel('x_2');

subplot(1,3,3); imagesc(x1v, x2v, diffU); axis xy; colorbar;
title('difference  u_{impl} - u_{expl}'); xlabel('x_1'); ylabel('x_2');

% Overlay feasibility boundary Umin=Umax
hold on;
[C,hc] = contour(X1, X2, Umin - Umax, [0 0], 'k--', 'LineWidth', 1.2); %#ok<ASGLU>
hold off;
