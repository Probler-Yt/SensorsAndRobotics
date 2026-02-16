clc; clear; close all;

% -------------------------------------------------------------
% Load the video file and prepare the VideoReader object
% -------------------------------------------------------------
vid = VideoReader('VideoOG.mp4');

% -------------------------------------------------------------
% INITIAL DETECTION STAGE
% -------------------------------------------------------------
% Read the first frame of the video and convert it to grayscale.
% This simplifies processing and prepares the frame for thresholding.
frame = readFrame(vid);
grayFrame = rgb2gray(frame);

% -------------------------------------------------------------
% Thresholding and mask creation
% -------------------------------------------------------------
% Otsu's method computes an adaptive threshold based on the image histogram.
% Pixels darker than the threshold are classified as foreground.
T = graythresh(grayFrame);
mask = grayFrame < uint8(T * 255);

% Morphological closing fills small gaps and smooths the segmented region.
mask = imclose(mask, strel('disk', 3));

% Remove small artefacts that are too small to be the robot.
mask = bwareaopen(mask, 300);

% -------------------------------------------------------------
% Blob extraction and region analysis
% -------------------------------------------------------------
% Extract connected components and their properties.
stats = regionprops(mask, 'BoundingBox', 'Area', 'PixelIdxList');

% Filter blobs by area to remove unrealistic candidates.
minArea = 1000;
maxArea = 20000;
stats = stats([stats.Area] >= minArea & [stats.Area] <= maxArea);

% -------------------------------------------------------------
% Scoring candidate blobs
% -------------------------------------------------------------
% Each blob is scored based on:
% - Mean intensity (darker regions score higher)
% - Intensity variance (more texture = more likely to be the robot)
scores = zeros(numel(stats),1);
for i = 1:numel(stats)
    px = stats(i).PixelIdxList;
    intens = double(grayFrame(px));
    scores(i) = (255 - mean(intens)) + 0.25 * var(intens);
end

% Select the blob with the highest score as the robot.
[~, idx] = max(scores);
initBox = stats(idx).BoundingBox;

% -------------------------------------------------------------
% Debug visualisation of the initial detection
% -------------------------------------------------------------
figure('Name','Initial Detection','Position',[100,100,1000,400]);
subplot(1,3,1); imshow(grayFrame); title('Gray Frame');
subplot(1,3,2); imshow(mask); title('Binary Mask');
subplot(1,3,3); imshow(frame); hold on;
rectangle('Position', initBox, 'EdgeColor', 'r', 'LineWidth', 2);
title('Initial Bounding Box'); hold off;

% -------------------------------------------------------------
% FEATURE-BASED TRACKING STAGE
% -------------------------------------------------------------
% Create a point tracker using Lucas–Kanade optical flow.
% The MaxBidirectionalError ensures only stable points are kept.
tracker = vision.PointTracker('MaxBidirectionalError', 2);

% Extract Shi–Tomasi corner features inside the initial bounding box.
points = detectMinEigenFeatures(grayFrame, 'ROI', initBox).Location;

% Initialise the tracker with the detected feature points.
initialize(tracker, points, grayFrame);

% -------------------------------------------------------------
% MAIN TRACKING LOOP
% -------------------------------------------------------------
figure('Name','Tracking','Position',[100,550,1400,450]);

while hasFrame(vid)
    % Read next frame and convert to grayscale.
    frame = readFrame(vid);
    grayFrame = rgb2gray(frame);

    % Track the feature points into the new frame.
    [pts, valid] = tracker(grayFrame);
    pts = pts(valid,:);  % Keep only valid tracked points.

    % If too few points remain, tracking is considered lost.
    if size(pts,1) < 5
        imshow(frame); title('Tracking Lost');
        drawnow;
        break;
    end

    % ---------------------------------------------------------
    % Reconstruct the bounding box from tracked points
    % ---------------------------------------------------------
    bbox = [min(pts(:,1)), ...
            min(pts(:,2)), ...
            max(pts(:,1)) - min(pts(:,1)), ...
            max(pts(:,2)) - min(pts(:,2))];

    % Crop the grayscale frame around the robot for inspection.
    robotGray = imcrop(grayFrame, bbox);

    % Draw the updated bounding box on the original frame.
    overlay = insertShape(frame, 'Rectangle', bbox, ...
                          'Color', 'green', 'LineWidth', 3);

    % ---------------------------------------------------------
    % Display tracking results
    % ---------------------------------------------------------
    subplot(1,2,1); imshow(robotGray); title('Robot Crop');
    subplot(1,2,2); imshow(overlay); title('Tracking Overlay');
    drawnow;
end
