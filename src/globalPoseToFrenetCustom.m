function frenet = globalPoseToFrenetCustom(track, x, y, yaw)
% globalPoseToFrenetCustom
% Global XY pose를 track centerline 기준 Frenet 상태로 변환한다.
%
% 입력:
%   track : 전처리된 track 구조체
%   x     : Global X position [m]
%   y     : Global Y position [m]
%   yaw   : Global heading [rad], CCW positive
%
% 출력 frenet:
%   s                      : track progress [m]
%   d                      : centerline lateral offset [m], left positive
%   trackYaw               : 투영점의 track heading [rad]
%   headingRelativeToTrack : yaw - trackYaw [rad]
%   projectionX/Y          : centerline 투영점
%   segmentIndex           : 가장 가까운 centerline segment
%   distanceToCenterline   : abs(d) [m]

arguments
    track struct
    x (1,1) double {mustBeFinite}
    y (1,1) double {mustBeFinite}
    yaw (1,1) double {mustBeFinite}
end

%% 1. Track centerline 좌표 가져오기
[centerX, centerY] = getCenterlineXY(track);

centerX = centerX(:);
centerY = centerY(:);

if numel(centerX) < 3
    error("Track centerline에는 최소 3개 점이 필요합니다.");
end

if numel(centerX) ~= numel(centerY)
    error("Track centerline X/Y 길이가 다릅니다.");
end

%% 2. 마지막 점이 첫 점과 중복이면 제거
closureDistance = hypot( ...
    centerX(end) - centerX(1), ...
    centerY(end) - centerY(1));

if closureDistance < 1e-9
    centerX(end) = [];
    centerY(end) = [];
end

numPoints = numel(centerX);
nextIndex = [2:numPoints, 1];

%% 3. 각 centerline segment 정의
segmentX = centerX(nextIndex) - centerX;
segmentY = centerY(nextIndex) - centerY;

segmentLengthSquared = segmentX.^2 + segmentY.^2;
segmentLength = sqrt(segmentLengthSquared);

validSegments = segmentLength > 1e-9;

if ~all(validSegments)
    error("Track centerline에 길이가 0인 segment가 있습니다.");
end

%% 4. Ego 위치를 각 segment에 투영
relativeX = x - centerX;
relativeY = y - centerY;

projectionRatio = ...
    (relativeX .* segmentX + relativeY .* segmentY) ...
    ./ segmentLengthSquared;

projectionRatio = min(max(projectionRatio, 0), 1);

projectionXAll = centerX + projectionRatio .* segmentX;
projectionYAll = centerY + projectionRatio .* segmentY;

distanceSquared = ...
    (x - projectionXAll).^2 + ...
    (y - projectionYAll).^2;

[~, closestSegment] = min(distanceSquared);

%% 5. 가장 가까운 segment의 tangent와 left normal
tangentX = segmentX(closestSegment) ...
    / segmentLength(closestSegment);

tangentY = segmentY(closestSegment) ...
    / segmentLength(closestSegment);

% Project convention: left-positive normal
leftNormalX = -tangentY;
leftNormalY = tangentX;

projectionX = projectionXAll(closestSegment);
projectionY = projectionYAll(closestSegment);

offsetX = x - projectionX;
offsetY = y - projectionY;

d = ...
    offsetX * leftNormalX + ...
    offsetY * leftNormalY;

%% 6. Track progress s 계산
if isfield(track, "s") && numel(track.s) >= numPoints

    trackS = track.s(:);
    segmentStartS = trackS(1:numPoints);

    % s가 0부터 시작하지 않는 경우 정규화
    segmentStartS = segmentStartS - segmentStartS(1);

else

    segmentStartS = [ ...
        0; ...
        cumsum(segmentLength(1:end-1)) ...
        ];
end

s = segmentStartS(closestSegment) ...
    + projectionRatio(closestSegment) ...
    * segmentLength(closestSegment);

if isfield(track, "length")
    trackLength = track.length;
else
    trackLength = sum(segmentLength);
end

s = mod(s, trackLength);

%% 7. Track heading 및 상대 heading
trackYaw = atan2(tangentY, tangentX);

headingRelativeToTrack = atan2( ...
    sin(yaw - trackYaw), ...
    cos(yaw - trackYaw));

%% 8. 출력 구조체
frenet.s = s;
frenet.d = d;

frenet.trackYaw = trackYaw;
frenet.headingRelativeToTrack = headingRelativeToTrack;

frenet.projectionX = projectionX;
frenet.projectionY = projectionY;

frenet.segmentIndex = closestSegment;
frenet.distanceToCenterline = abs(d);

end


function [centerX, centerY] = getCenterlineXY(track)
% 여러 track 필드 형식을 지원한다.

if isfield(track, "x") && isfield(track, "y")

    centerX = track.x;
    centerY = track.y;

elseif isfield(track, "xy")

    validateattributes( ...
        track.xy, ...
        {"numeric"}, ...
        {"2d", "ncols", 2});

    centerX = track.xy(:,1);
    centerY = track.xy(:,2);

elseif isfield(track, "centerline")

    validateattributes( ...
        track.centerline, ...
        {"numeric"}, ...
        {"2d", "ncols", 2});

    centerX = track.centerline(:,1);
    centerY = track.centerline(:,2);

elseif isfield(track, "centerLine")

    validateattributes( ...
        track.centerLine, ...
        {"numeric"}, ...
        {"2d", "ncols", 2});

    centerX = track.centerLine(:,1);
    centerY = track.centerLine(:,2);

else

    error( ...
        "Track 구조체에서 centerline 좌표를 찾을 수 없습니다. " + ...
        "지원 필드: x/y, xy, centerline, centerLine");
end

end