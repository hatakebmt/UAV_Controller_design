%% Position trajectory generation (Climb → RRT 2D Cruise → Descent)
function [X_ref, X_dot_ref, X_dot_dot_ref, ...
          Y_ref, Y_dot_ref, Y_dot_dot_ref, ...
          Z_ref, Z_dot_ref, Z_dot_dot_ref, ...
          psi_ref] = trajectory_generator(t, start_xy, goal_xy, height_i, height_f)

% ===== Lấy hằng số =====
C  = initial_constants();
Ts = C('Ts');
innerDyn_length = C('innerDyn_length');

% Các tham số mặc định / đọc từ constants (nếu thiếu thì lấy default)
H        = iffKey(C,'H_cruise', max([height_i height_f])+2);
bounds   = iffKey(C,'bounds',   [-6 6 -6 6]);     % [xmin xmax ymin ymax]
radars   = iffKey(C,'radars',   []);              % không dùng nếu radars_random=true
nObs     = iffKey(C,'num_obs',  5);
rMin     = iffKey(C,'rad_rmin', 0.6);
rMax     = iffKey(C,'rad_rmax', 1.2);
safeSG   = iffKey(C,'rad_safeSG', 0.8);

% >>> CHỈ THÊM BỔ SUNG Ở ĐÂY: luôn random obstacles mỗi lần chạy <<<
radars_random = iffKey(C,'radars_random', true);  % mặc định ngẫu nhiên
if radars_random
    rng('shuffle');  % thay đổi seed mỗi lần RUN
    radars = sampleRandomRadars(nObs, bounds, rMin, rMax, start_xy, goal_xy, safeSG);
end
% <<< HẾT PHẦN BỔ SUNG >>>

% ===== phân bổ số mẫu cho 3 pha theo chiều dài vector t =====
N  = max(numel(t), 10);
Nc = max(3, round(0.20*N));   % climb ~20%
Nd = max(3, round(0.20*N));   % descent ~20%
Nw = max(3, N - Nc - Nd + 2); % cruise ~60%
if Nc + Nw + Nd - 2 ~= N, Nw = N - Nc - Nd + 2; end

% ===== Pha 1: Climb (đứng yên XY, tăng Z) =====
x1 = repmat(start_xy(1), 1, Nc);
y1 = repmat(start_xy(2), 1, Nc);
z1 = linspace(height_i, H, Nc);

% ===== Pha 2: Cruise 2D với RRT (tránh radars) =====
[rawPath, Vtree, Etree] = rrt2D_path_anim(start_xy, goal_xy, radars, bounds);

% Làm mượt: shortcut + spline
shortPath = shortcutSmooth2D(rawPath, radars, 400);
s_raw = [0; cumsum(vecnorm(diff(shortPath,1,1),2,2))];
if s_raw(end) < 1e-6, s_raw(end) = 1; end
ppx = spline(s_raw, shortPath(:,1).');
ppy = spline(s_raw, shortPath(:,2).');
s_query = linspace(0, s_raw(end), Nw);
x2 = ppval(ppx, s_query);
y2 = ppval(ppy, s_query);
z2 = H * ones(1, Nw);

% Lưu để vẽ 3D (tuỳ chọn)
assignin('base','RRT_TREE', struct('V',Vtree,'E',Etree, ...
    'radars',radars,'path_raw',rawPath,'path_smooth',[x2(:) y2(:)],'H',H));

% ===== Pha 3: Descent =====
x3 = repmat(goal_xy(1), 1, Nd);
y3 = repmat(goal_xy(2), 1, Nd);
z3 = linspace(H, height_f, Nd);

% ===== Ghép & khớp độ dài đúng N =====
x = [x1, x2(2:end), x3(2:end)];  x = x(1:N);
y = [y1, y2(2:end), y3(2:end)];  y = y(1:N);
z = [z1, z2(2:end), z3(2:end)];  z = z(1:N);

% ===== Tính đạo hàm =====
dt_outer = Ts*innerDyn_length;
dx  = gradient(x, dt_outer);   dy  = gradient(y, dt_outer);   dz  = gradient(z, dt_outer);
ddx = gradient(dx, dt_outer);  ddy = gradient(dy, dt_outer);  ddz = gradient(dz, dt_outer);

% ===== Yaw =====
psi = unwrap(atan2(dy, dx));

% ===== Gói dữ liệu đầu ra =====
tt = t(:);
X_ref         = [tt, x(:)];
X_dot_ref     = [tt, dx(:)];
X_dot_dot_ref = [tt, ddx(:)];
Y_ref         = [tt, y(:)];
Y_dot_ref     = [tt, dy(:)];
Y_dot_dot_ref = [tt, ddy(:)];
Z_ref         = [tt, z(:)];
Z_dot_ref     = [tt, dz(:)];
Z_dot_dot_ref = [tt, ddz(:)];
psi_ref       = [tt, psi(:)];

% (tuỳ chọn) Vẽ 3D cây & đường ở z=H
plotTree3D_ifAvailable();

end % === trajectory_generator ===


%% ================== HÀM PHỤ ==================
function out = iffKey(M,key,default)
    if isKey(M,key), out = M(key); else, out = default; end
end

% ----- Random obstacles (vùng tròn) -----
function radars = sampleRandomRadars(nObs, bounds, rMin, rMax, start_xy, goal_xy, safeSG)
xmin=bounds(1); xmax=bounds(2); ymin=bounds(3); ymax=bounds(4);
radars = zeros(0,3);
trials = 0; maxTrials = 2000;
while size(radars,1) < nObs && trials < maxTrials
    trials = trials + 1;
    r  = rMin + rand*(rMax - rMin);
    xc = xmin + r + rand*( (xmax - r) - (xmin + r) );
    yc = ymin + r + rand*( (ymax - r) - (ymin + r) );
    c  = [xc yc r];

    if norm([xc yc]-start_xy) < (r + safeSG), continue; end
    if norm([xc yc]-goal_xy ) < (r + safeSG), continue; end
    if any( vecnorm(radars(:,1:2) - [xc yc],2,2) < (radars(:,3) + r*0.6) ), continue; end

    radars(end+1,:) = c;
end
end

% ---------- RRT + ANIMATION (loang hết bản đồ trước, rồi backtrack) ----------
function [path, V, E] = rrt2D_path_anim(start_xy, goal_xy, radars, bounds, exploreAll)
if nargin < 5, exploreAll = true; end

maxNodes   = 3000;
stepSize   = 0.5;
goalBias   = 0.25;
goalThresh = 0.6;

V = start_xy;  P = 0;  E = [];
mins = [bounds(1) bounds(3)];
maxs = [bounds(2) bounds(4)];

fig = figure('Name','RRT : loang cây (xám) → backtrack (xanh) → smoothing (cam)');
ax  = axes(fig); hold(ax,'on'); axis(ax,'equal'); grid(ax,'on');
xlim(ax, [bounds(1) bounds(2)]); ylim(ax, [bounds(3) bounds(4)]);
xlabel(ax,'x [m]'); ylabel(ax,'y [m]');

for i=1:size(radars,1)
    th = linspace(0,2*pi,120);
    xx = radars(i,1)+radars(i,3)*cos(th);
    yy = radars(i,2)+radars(i,3)*sin(th);
    fill(ax,xx,yy,[1 0 0],'FaceAlpha',0.15,'EdgeColor',[1 0 0]);
end
plot(ax,start_xy(1),start_xy(2),'g*','LineWidth',1.8);
plot(ax,goal_xy(1), goal_xy(2), 'm*','LineWidth',1.8);

goalHitIdx = NaN;
for k = 1:maxNodes
    if rand < goalBias, qrand = goal_xy;
    else, qrand = mins + rand(1,2).*(maxs - mins);
    end

    [~,idx] = min(sum((V - qrand).^2,2));
    qnear = V(idx,:);
    d = qrand - qnear; n = norm(d);
    if n < 1e-9, continue; end
    qnew = qnear + stepSize * (d/n);

    if ~segmentCollision(qnear, qnew, radars)
        V = [V; qnew]; P = [P; idx]; E = [E; qnear qnew];
        plot(ax,[qnear(1) qnew(1)],[qnear(2) qnew(2)],'-','Color',[.75 .75 .75]);
        if mod(k,10)==0, title(ax,sprintf('Nodes: %d / %d',size(V,1),maxNodes)); end
        drawnow limitrate;

        if ~exploreAll && norm(qnew - goal_xy) < goalThresh && ~segmentCollision(qnew, goal_xy, radars)
            V = [V; goal_xy]; P = [P; size(V,1)-1]; E = [E; qnew goal_xy];
            goalHitIdx = size(V,1); break;
        end
    end
end

if isnan(goalHitIdx)
    [~,idxNearGoal] = min(sum((V - goal_xy).^2,2));
    qnear = V(idxNearGoal,:);
    if ~segmentCollision(qnear, goal_xy, radars)
        V = [V; goal_xy]; P = [P; idxNearGoal]; E = [E; qnear goal_xy];
        plot(ax,[qnear(1) goal_xy(1)],[qnear(2) goal_xy(2)],'-','Color',[.75 .75 .75]);
        goalHitIdx = size(V,1);
    else
        qcurr = qnear; parent = idxNearGoal;
        while norm(qcurr - goal_xy) > stepSize
            d = goal_xy - qcurr; d = d/norm(d);
            qnext = qcurr + stepSize*d;
            if segmentCollision(qcurr, qnext, radars), break; end
            V = [V; qnext]; P = [P; parent]; E = [E; qcurr qnext];
            plot(ax,[qcurr(1) qnext(1)],[qcurr(2) qnext(2)],'-','Color',[.75 .75 .75]);
            drawnow limitrate;
            parent = size(V,1); qcurr = qnext;
        end
        if norm(qcurr - goal_xy) <= stepSize && ~segmentCollision(qcurr,goal_xy,radars)
            V = [V; goal_xy]; P = [P; parent]; E = [E; qcurr goal_xy];
            plot(ax,[qcurr(1) goal_xy(1)],[qcurr(2) goal_xy(2)],'-','Color',[.75 .75 .75]);
            goalHitIdx = size(V,1);
        end
    end
end

if ~isnan(goalHitIdx)
    path = goal_xy; cur = goalHitIdx;
    hbt  = plot(ax, path(end,1), path(end,2), 'b-','LineWidth',1.8);
    while cur > 0
        path = [V(cur,:); path]; cur = P(cur);
        set(hbt,'XData',path(:,1),'YData',path(:,2)); drawnow limitrate;
    end
    if norm(path(1,:) - start_xy) > 1e-9
        path = [start_xy; path];
        set(hbt,'XData',path(:,1),'YData',path(:,2)); drawnow;
    end
else
    path = [start_xy; goal_xy];
    plot(ax, path(:,1), path(:,2), 'b--', 'LineWidth',1.4);
end

title(ax,'RRT: loang cây (xám) → backtrack (xanh) → smoothing (cam)');
end

% ----- Kiểm tra va chạm -----
function col = pointCollision(p, radars)
col = false;
for i=1:size(radars,1)
    if norm(p - radars(i,1:2)) < radars(i,3), col = true; return; end
end
end
function col = segmentCollision(p1, p2, radars)
col = false;
for s = linspace(0,1,16)
    p = (1-s)*p1 + s*p2;
    if pointCollision(p, radars), col = true; return; end
end
end

% ----- Shortcut smoothing (xoá góc gắt) -----
function pathS = shortcutSmooth2D(path, radars, iters)
if size(path,1) <= 2, pathS = path; return; end
pathS = path;
for k=1:iters
    if size(pathS,1) <= 2, break; end
    i = randi([1, size(pathS,1)-2]);
    j = randi([i+2, size(pathS,1)]);
    if ~segmentCollision(pathS(i,:), pathS(j,:), radars)
        pathS = [pathS(1:i,:); pathS(j:end,:)];
    end
end
try
    plot(pathS(:,1), pathS(:,2), '-', 'LineWidth',1.6, 'Color',[1 0.5 0]); % orange
catch
end
end

% ----- Vẽ 3D nếu đã có TREE trong base -----
function plotTree3D_ifAvailable()
if evalin('base','exist(''RRT_TREE'',''var'')')
    T = evalin('base','RRT_TREE');
    figure('Name','RRT tree & paths at z = H'); hold on; grid on; axis equal; view(35,25);
    xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
    for i=1:size(T.radars,1)
        th = linspace(0,2*pi,120);
        xx = T.radars(i,1)+T.radars(i,3)*cos(th);
        yy = T.radars(i,2)+T.radars(i,3)*sin(th);
        zz = T.H*ones(size(th));
        fill3(xx,yy,zz,[1 0 0],'FaceAlpha',0.15,'EdgeColor',[1 0 0]);
    end
    for i=1:size(T.E,1)
        plot3(T.E(i,[1 3]), T.E(i,[2 4]), [T.H T.H], '-', 'Color',[0.75 0.75 0.75]);
    end
    plot3(T.path_raw(:,1),   T.path_raw(:,2),   T.H*ones(size(T.path_raw,1),1),   'b--','LineWidth',1.2);
    plot3(T.path_smooth(:,1),T.path_smooth(:,2),T.H*ones(size(T.path_smooth,1),1),'Color',[1 0.5 0],'LineWidth',1.8);
    legend('obstacle','tree','raw','smooth');
end
end
