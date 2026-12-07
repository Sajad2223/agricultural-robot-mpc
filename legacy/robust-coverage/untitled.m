% Read the image
image = imread('Big_ARG.jpg');

% Convert the image to HSV color space
hsvImage = rgb2hsv(image);

% Extract the hue, saturation, and value channels
hue = hsvImage(:,:,1);
saturation = hsvImage(:,:,2);
value = hsvImage(:,:,3);

% Define thresholds for green color in HSV
hueThresholdLow = 0.25; % Adjust these values as needed
hueThresholdHigh = 0.40;
saturationThresholdLow = 0.3;
saturationThresholdHigh = 1.0;
valueThresholdLow = 0.2;
valueThresholdHigh = 0.9;

% Create a binary mask for green areas
greenMask = (hue >= hueThresholdLow) & (hue <= hueThresholdHigh) & ...
            (saturation >= saturationThresholdLow) & (saturation <= saturationThresholdHigh) & ...
            (value >= valueThresholdLow) & (value <= valueThresholdHigh);

% Perform morphological operations to clean up the mask
greenMask = imclose(greenMask, strel('rectangle', [20, 20]));
greenMask = imopen(greenMask, strel('rectangle', [5, 5]));
greenMask = imfill(greenMask, 'holes');

% Label connected components
connectedComponents = bwconncomp(greenMask);

% Get the bounding boxes and area of each connected component
stats = regionprops(connectedComponents, 'BoundingBox', 'Area');

% Define a minimum area threshold to filter out small components
minAreaThreshold = 1500; % Adjust this value based on the size of your image and objects

% Define the expansion amount for the bounding boxes
expansionAmount = 10; % Adjust this value to control the expansion size

% Sort the bounding boxes by the top-left corner (y, x)
[~, sortedIdx] = sortrows(reshape([stats.BoundingBox], 4, []), [2, 1]);

% Display the original image
imshow(image);
hold on;

% Draw larger rectangles around each detected plant that meets the area threshold
for k = 1 : length(sortedIdx)
    idx = sortedIdx(k);
    
    if stats(idx).Area >= minAreaThreshold
        % Get the original bounding box
        bbox = stats(idx).BoundingBox;
        
        % Expand the bounding box
        expandedBBox = [bbox(1) - expansionAmount, bbox(2) - expansionAmount, ...
                        bbox(3) + 2 * expansionAmount, bbox(4) + 2 * expansionAmount];
        
        % Ensure the expanded bounding box is within the image boundaries
        expandedBBox(1) = max(expandedBBox(1), 1);
        expandedBBox(2) = max(expandedBBox(2), 1);
        expandedBBox(3) = min(expandedBBox(3), size(image, 2) - expandedBBox(1));
        expandedBBox(4) = min(expandedBBox(4), size(image, 1) - expandedBBox(2));
        
        % Calculate the coordinates of the corners
        x1 = expandedBBox(1);
        y1 = expandedBBox(2);
        x2 = x1 + expandedBBox(3);
        y2 = y1 + expandedBBox(4);
        
        % Store the corners in the array
        cornersArray1 = [cornersArray1; x1, y1; x2, y1];
        cornersArray2 = [cornersArray2; x1 ,y2; x2, y2];
        if counter==10
            counter = 0;
            cornersArray = [cornersArray;cornersArray1;cornersArray2];
            cornersArray1 = [];
            cornersArray2 = [];
        end
        counter = counter +1;
        
        % Draw the expanded bounding box
        rectangle('Position', expandedBBox, 'EdgeColor', 'r', 'LineWidth', 2);
        
        % Display the number inside each rectangle
        rectangleCenterX = (x1 + x2) / 2;
        rectangleCenterY = (y1 + y2) / 2;
        text(rectangleCenterX, rectangleCenterY, num2str(k), 'Color', 'r', 'FontSize', 12, 'HorizontalAlignment', 'Center');
    end
end

hold off;
% Save the coordinates to a text file with two columns (x, y)
coordinates = bboxesSorted(:, 1:2); % Only top-left corner coordinates
save('rectangle_corners.txt', 'coordinates', '-ascii');