%% mpQP: Explicit piecewise-affine control for u in R^2, x in R^2, Au <= b0 + Bx
% - Enumerate active sets J (|J|<=2), solve KKT -> u = K_J x + k_J
% - Validate regions (primal & dual feasibility), plot partition in x-space
% Author: You + ChatGPT

clear; clc; close all;

%% ---------- QP data ------------------------------------------------------
% min_u  1/2 u' H u + (S x + s)' u
% s.t.   A u <= b0 + B x
% Dimensions: u in R^2, x in R^2, m=3 inequalities

H = [4 1; 1 3];                     % PD
S = [1 -0.5; 0.2 0.8];              % linear-in-x term
s = [0; 0];

A  = [ 1  0;
      -1  1;
       0  1 ];                      % m=3
b0 = [1.2; 0.5; 0.8];
B  = [ 0.20 -0.10;
      -0.10  0.15;
       0.05  0.10];

m  = size(A,1);  nu = size(H,1);  nx = size(S,2);

% Functions
b_of_x   = @(x) b0 + B*x;
u_uncon  = @(x) -H \ (S*x + s);

%% ---------- Grid in parameter space x -----------------------------------
x1_lim = [-3 3];  x2_lim = [-3 3];
nx1 = 181; nx2 = 181;
x1v = linspace(x1_lim(1), x1_lim(2), nx1);
x2v = linspace(x2_lim(1), x2_lim(2), nx2);
[X1,X2] = meshgrid(x1v,x2v);

tol_act = 1e-8;      % equality tolerance for active constraints
tol_ineq = 1e-8;     % inequality tolerance
tol_dual = -1e-10;   % allow tiny negative due to rounding

%% ---------- Enumerate active sets J (|J|=0,1,2) -------------------------
Jsets = {[]};
for i=1:m, Jsets{end+1} = i; end
for i=1:m
  for j=i+1:m
    Jsets{end+1} = [i j];
  end
end

nJ = numel(Jsets);
laws(nJ) = struct('J',[],'K',[],'k',[],'Klam',[],'klam',[],'validMask',[]);

% Pre-build constant KKT blocks and RHS map for each J:
for idx = 1:nJ
  J = Jsets{idx};
  AJ = A(J,:);                 % |J| x 2
  BJ = B(J,:);  b0J = b0(J);   % |J| x 2; |J| x 1

  % KKT system:
  % [ H  AJ' ] [u]   = [ -S  -s ] [x;1]
  % [ AJ  0  ] [λ]     [  BJ  b0J]
  W = [H, AJ'; AJ, zeros(numel(J))];

  % Build RHS columns for x1, x2, 1
  R = [ -S , -s ; BJ , b0J ];               % (2+|J|) x 3

  % Solve for affine maps [u;λ] = W \ R * [x;1]
  Xcols = W \ R;                             % (2+|J|) x 3
  K_u = Xcols(1:nu,1:2);     k_u = Xcols(1:nu,3);
  K_l = Xcols(nu+1:end,1:2); k_l = Xcols(nu+1:end,3);

  laws(idx).J    = J;
  laws(idx).K    = K_u;      laws(idx).k    = k_u;
  laws(idx).Klam = K_l;      laws(idx).klam = k_l;
  laws(idx).validMask = false(size(X1));
end

%% ---------- Classify each x to one valid law (region) -------------------
Region = zeros(size(X1));         % 0=none/invalid
Ustar  = nan(size(X1));           % store u1 just for visualization
Vstar  = nan(size(X1));           % store u2

for p = 1:numel(X1)
  x = [X1(p); X2(p)];
  b = b_of_x(x);

  chosen = 0;
  for idx = 1:nJ
    J = laws(idx).J;
    % Candidate affine solution
    u = laws(idx).K * x + laws(idx).k;
    % Duals
    lamJ = laws(idx).Klam * x + laws(idx).klam;

    % Check primal feasibility
    res = A*u - b;                   % <= 0 required
    primal_ok = all(res <= tol_ineq);

    % Check equalities for active ones & dual feasibility
    eq_ok  = true;
    dual_ok = true;
    if ~isempty(J)
      eq_ok  = all(abs(A(J,:)*u - b(J)) <= 1e-6);
      dual_ok = all(lamJ >= tol_dual);
    end

    % LICQ/KKT matrix non-singular already implicit (W invertible). 
    if primal_ok && eq_ok && dual_ok
      chosen = idx; break;           % first matching law wins
    end
  end

  if chosen>0
    Region(p) = chosen;
    laws(chosen).validMask(p) = true;
    Ustar(p) = u(1); Vstar(p) = u(2);
  end
end

%% ---------- Print found explicit laws (only those with any valid points) -
fprintf('==== Explicit mpQP laws (affine) discovered ====\n');
for idx = 1:nJ
  if any(laws(idx).validMask,'all')
    J = laws(idx).J;
    K = laws(idx).K; k = laws(idx).k;
    fprintf('Region #%d  Active set J = {%s}\n', idx, sprintf('%d ', J));
    fprintf('  u(x) = K x + k, with\n');
    disp(K);
    disp(k);
  end
end

%% ---------- Plot partition in x-space -----------------------------------
figure('Color','w'); 
imagesc(x1v,x2v,Region); axis xy; colorbar;
title('Active-set partition in parameter space x'); xlabel('x_1'); ylabel('x_2');

% Overlay feasibility of bounds (quick interior check via unconstrained u)
% Not necessary, but show where problem tends to be feasible.
hold on;
% Draw some boundaries (optional): for each constraint A_i u = b_i(x) using u=unconstrained
UU = u_uncon([X1(:) X2(:)]');               % unconstrained u (2 x N)
UU = reshape(UU,2,size(X1,1),size(X1,2));
phi = zeros(size(X1));
for i=1:m
  phi(:) = A(i,1)*squeeze(UU(1,:,:)) + A(i,2)*squeeze(UU(2,:,:)) - (b0(i) + B(i,1)*X1 + B(i,2)*X2);
  contour(X1,X2,phi,[0 0],'k--','LineWidth',0.8);
end
hold off;

%% ---------- Sanity check vs implicit solver on a few random x -----------
rng(0);
opts = optimoptions('quadprog','Display','off','OptimalityTolerance',1e-10, ...
    'ConstraintTolerance',1e-10,'StepTolerance',1e-12);

for t = 1:8
  xr = [rand*6-3; rand*6-3];
  br = b_of_x(xr);
  % implicit
  [u_imp,~,ef] = quadprog(H, (S*xr + s), A, br, [], [], [], [], [], opts);
  if ef<=0, continue; end
  % explicit (look up region)
  % evaluate all valid laws and pick the one that satisfies feasibility
  found=false;
  for idx=1:nJ
    if ~any(laws(idx).validMask,'all'), continue; end
    uex = laws(idx).K*xr + laws(idx).k;
    if all(A*uex - br <= 1e-6)
      fprintf('x=[%.2f %.2f]^T  u_imp=[%.4f %.4f]^T  u_expl=[%.4f %.4f]^T  (J=%s)\n', ...
        xr(1),xr(2), u_imp(1),u_imp(2), uex(1),uex(2), mat2str(laws(idx).J));
      found=true; break;
    end
  end
  if ~found
    fprintf('x=[%.2f %.2f]^T  No explicit law matched (likely outside valid regions)\n', xr(1),xr(2));
  end
end
