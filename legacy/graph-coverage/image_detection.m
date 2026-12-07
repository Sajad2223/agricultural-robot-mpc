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
stats2 = stats(1);
% Define a minimum area threshold to filter out small components
minAreaThreshold = 1500; % Adjust this value based on the size of your image and objects

% Define the expansion amount for the bounding boxes
expansionAmount = 10; % Adjust this value to control the expansion size

stats = stats([stats.Area] >= minAreaThreshold);
% Sort the rectangles by (y, x) coordinates of the top-left corner
% Each element of stats contains a BoundingBox, which is a 4-element vector:
% [x, y, width, height]
% Initialize an empty matrix to store the x, y coordinates
coordinatesMatrix = [];
for k = 1 : length(stats)
    % Extract the x, y coordinates from the BoundingBox
    x = stats(k).BoundingBox(1); % x-coordinate of the top-left corner
    y = stats(k).BoundingBox(2); % y-coordinate of the top-left corner
    
    % Append the (x, y) coordinates to the matrix
    coordinatesMatrix = [coordinatesMatrix; x, y];
end


% Example list of rectangle centers (replace with actual coordinates)
centers = coordinatesMatrix;

% Define a threshold for grouping into columns
x_threshold = 15; % Adjust based on spacing between columns

% Step 1: Sort centers by X-coordinate
sorted_by_x = sortrows(centers, 1);

% Step 2: Group into columns based on X-coordinate proximity
columns = {};
current_column = sorted_by_x(1, :);

for i = 2:size(sorted_by_x, 1)
    if abs(sorted_by_x(i, 1) - current_column(end, 1)) <= x_threshold
        current_column = [current_column; sorted_by_x(i, :)];
    else
        columns{end+1} = current_column; %#ok<AGROW>
        current_column = sorted_by_x(i, :);
    end
end
columns{end+1} = current_column; % Add the last column

% Step 3: Sort each column by Y-coordinate
for i = 1:length(columns)
    columns{i} = sortrows(columns{i}, 2);
end

% Flatten the sorted list column-wise
column_sorted = vertcat(columns{:});

% Display the result
disp('Column-wise sorted coordinates:');
disp(column_sorted);

[isMatch, indices] = ismember(column_sorted, centers, 'rows');

% [sorted, sortIdx] = sortrows(coordinatesMatrix, 1);

% Reorder the stats array based on the sorted indices
stats = stats(indices);
% Initialize an array to store the coordinates of the corners
cornersArray1 = [];
cornersArray2 = [];
cornersArray = [];
counter = 1;
% Display the original image
imshow(image);
hold on;

% Draw larger rectangles around each detected plant that meets the area threshold
for k = 1 : length(stats)
    
    if stats(k).Area >= minAreaThreshold
        % Get the original bounding box
        bbox = stats(k).BoundingBox;
        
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
        cornersArray1 = [cornersArray1; x1, y1; x1 ,y2];
        cornersArray2 = [cornersArray2; x2, y1; x2, y2];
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
        % text(rectangleCenterX, rectangleCenterY, num2str(k), 'Color', 'r', 'FontSize', 12, 'HorizontalAlignment', 'Center');
    end
end

hold off;

% Combine x and y coordinates into a single array
coordinates = cornersArray;
coordinates = round(cornersArray);
% Save the coordinates to a text file with two columns (x, y)
save('point2.txt', 'coordinates', '-ascii');

fileID = fopen('point2.txt', 'w');

% Write the coordinates to the file in integer format
for i = 1:size(coordinates, 1)
    fprintf(fileID, '%d %d\n', coordinates(i, 1), coordinates(i, 2));
end

% Close the file
fclose(fileID);

