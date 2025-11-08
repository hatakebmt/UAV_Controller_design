%% Parametric QP with explicit piecewise-affine solution and polytopic regions
% Solve, print explicit laws u*(x), and plot polytopic partitions in x-space.
% Author: You + ChatGPT

clear; clc; close all;

%% ---- Problem definition -------------------------------------------------
% Decision: u \in R (single input)
% Parameter: x = [x1; x2] \in R^2  (e.g., tracking error states)
%
% Cost (quadratic, matrix form):   J(u;x) = 0.5*u'*H*u + (F*x + f0)'*u
% With scalar u, H = h > 0; F is 1x2; f0 is scalar offset.
%
% Affine state-dependent input constraints:
%   Umin(x) <= u <= Umax(x),
%   where Umin(x) = b0 + b'*x,  Umax(x) = a0 + a'*x.
%
% Explicit solution:
%   u0(x) = -H^{-1} (F*x + f0)         (unconstrained minimizer, affine in x)
%   u*(x) = min{ Umax(x), max{ Umin(x), u0(x) } }

% Quadratic term
h  = 2.0;                      % H = [h], PD
H  = h;

% Linear term in cost (depends on x)
F  = [1.20, -0.80];            % size 1x2
f0 = 0.0;                      % scalar offset
% => u0(x) = -(1/h)*(F*x + f0)

% State-dependent bounds
a0 =  0.60;    a  = [-0.10;  0.25];   % Umax(x) = a0 + a'*x
b0 = -0.50;    b  = [ 0.30; -0.20];   % Umin(x) = b0 + b'*x

% State domain to visualize
x1_lim = [-3, 3];
x2_lim = [-3, 3];

%% ---- Explicit affine expressions ---------------------------------------
% u0(x) = k0 + k'*x
k  = -(1/H)*F.';              % 2x1
k0 = -(1/H)*f0;               % scalar

fprintf('Explicit affine laws (in x=[x1;x2]):\n');
fprintf('  u0(x)     = k0 + k''*x   with k0 = %.4f,  k = [%.4f; %.4f]\n', k0, k(1), k(2));
fprintf('  Umin(x)   = b0 + b''*x   with b0 = %.4f,  b = [%.4f; %.4f]\n', b0, b(1), b(2));
fprintf('  Umax(x)   = a0 + a''*x   with a0 = %.4f,  a = [%.4f; %.4f]\n\n', a0, a(1), a(2));

% Region boundaries are given by lines:
%   u0(x) = Umin(x)   <=>  (k - b)' x = (b0 - k0)
%   u0(x) = Umax(x)   <=>  (k - a)' x = (a0 - k0)
% Feasible state set (so that interval is nonempty):
%   Umin(x) <= Umax(x) <=> (b - a)' x <= (a0 - b0)   (half-space)

%% ---- Grid and classification to plot polytopic partitions --------------
nx = 350; ny = 350;
x1v = linspace(x1_lim(1), x1_lim(2), nx);
x2v = linspace(x2_lim(1), x2_lim(2), ny);
[X1, X2] = meshgrid(x1v, x2v);

% Evaluate affine functions on grid
U0   = k0 + k(1)*X1 + k(2)*X2;
Umin = b0 + b(1)*X1 + b(2)*X2;
Umax = a0 + a(1)*X1 + a(2)*X2;

% Feasible set (non-empty input interval)
FEA = Umin <= Umax;

% Classify regions:
% 1 = interior (Umin <= u0 <= Umax); 2 = lower-active; 3 = upper-active; 0 = infeasible
REG = zeros(size(X1));
REG(FEA & (U0 >= Umin) & (U0 <= Umax)) = 1;      % interior
REG(FEA & (U0 <  Umin))                = 2;      % lower-active
REG(FEA & (U0 >  Umax))                = 3;      % upper-active
% Outside FEA remains 0 (infeasible)

% Compute explicit u*(x)
Ustar = U0;
Ustar(U0 < Umin) = Umin(U0 < Umin);
Ustar(U0 > Umax) = Umax(U0 > Umax);
Ustar(~FEA)      = NaN;

%% ---- Plot partitions and boundaries ------------------------------------
figure('Color','w'); hold on; box on;
% Shade regions
cmap = [0.9 0.9 0.9;  % infeasible
        0.8 1.0 0.8;  % interior
        1.0 0.9 0.7;  % lower-active
        0.7 0.9 1.0]; % upper-active
REGp = REG; REGp(REGp==0) = 1;    % map 0->1 for colormap indexing
imagesc(x1v, x2v, REGp); set(gca,'YDir','normal');
colormap(cmap);
caxis([0.5 4.5]);

% Draw boundary lines: u0 = Umin and u0 = Umax (as contours)
contour(X1, X2, U0 - Umin, [0 0], 'k-', 'LineWidth', 1.5);   % u0 = Umin
contour(X1, X2, U0 - Umax, [0 0], 'k-', 'LineWidth', 1.5);   % u0 = Umax
contour(X1, X2, Umin - Umax, [0 0], 'r--', 'LineWidth', 1.2);% feasibility boundary Umin=Umax

% Decorations
legend({'', 'Interior (u*=u0)', 'Lower-active (u*=Umin)', 'Upper-active (u*=Umax)'}, ...
       'Location','northoutside','Orientation','horizontal','Box','off');
title('Polytopic partition in parameter space x = [x_1, x_2]^T');
xlabel('x_1'); ylabel('x_2');
xlim(x1_lim); ylim(x2_lim);
grid on; hold off;

%% ---- (Optional) Sample u*(x) surface plot over feasible set ------------
figure('Color','w'); hold on; box on;
surf(X1, X2, Ustar, 'EdgeColor','none'); view(30,30);
xlabel('x_1'); ylabel('x_2'); zlabel('u^*(x)');
title('Explicit control law u^*(x) (piecewise-affine)');
colorbar; grid on; hold off;

%% ---- Print symbolic-looking region definitions -------------------------
% Lines in form L'*x = r
L1 = (k - b);  r1 = (b0 - k0);   % boundary u0 = Umin
L2 = (k - a);  r2 = (a0 - k0);   % boundary u0 = Umax
Lf = (b - a);  rf = (a0 - b0);   % feasibility boundary Umin <= Umax

fprintf('Region boundaries (half-space notation L''x <= r):\n');
fprintf('  Feasible set:      (b - a)'' x <= (a0 - b0)  ->  [%.3f; %.3f]'' x <= %.3f\n', Lf(1), Lf(2), rf);
fprintf('  u0 = Umin line:    (k - b)'' x = (b0 - k0)   ->  [%.3f; %.3f]'' x = %.3f\n', L1(1), L1(2), r1);
fprintf('  u0 = Umax line:    (k - a)'' x = (a0 - k0)   ->  [%.3f; %.3f]'' x = %.3f\n\n', L2(1), L2(2), r2);

fprintf('Explicit (piecewise-affine) control law:\n');
fprintf('  Interior:      if  Umin(x) <= u0(x) <= Umax(x)   ->  u*(x) = u0(x) = %.3f + [%.3f %.3f] * x\n', k0, k(1), k(2));
fprintf('  Lower-active:  if  u0(x) <  Umin(x)              ->  u*(x) = Umin(x) = %.3f + [%.3f %.3f] * x\n', b0, b(1), b(2));
fprintf('  Upper-active:  if  u0(x) >  Umax(x)              ->  u*(x) = Umax(x) = %.3f + [%.3f %.3f] * x\n', a0, a(1), a(2));
