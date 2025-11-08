function radars = sampleRandomRadars(nObs, bounds, rMin, rMax, start_xy, goal_xy, safeSG)
% Sinh nObs đĩa [xc yc r] trong bounds, tránh chồng lấn quá mạnh
xmin=bounds(1); xmax=bounds(2); ymin=bounds(3); ymax=bounds(4);
radars = zeros(0,3);
trials = 0; maxTrials = 4000;

while size(radars,1) < nObs && trials < maxTrials
    trials = trials + 1;
    r  = rMin + rand*(rMax - rMin);
    xc = xmin + r + rand*((xmax - r) - (xmin + r));
    yc = ymin + r + rand*((ymax - r) - (ymin + r));

    % tránh rất gần start / goal
    if norm([xc yc]-start_xy) < (r + safeSG), continue; end
    if norm([xc yc]-goal_xy ) < (r + safeSG), continue; end

    % tránh overlap mạnh với các đĩa trước đó
    if ~isempty(radars)
        if any( vecnorm(radars(:,1:2) - [xc yc], 2, 2) < (radars(:,3) + 0.7*r) )
            continue;
        end
    end
    radars(end+1,:) = [xc yc r];
end
end
