image = imread('Big_ARG.jpg');

% Convert the image to HSV color space
hsvImage = rgb2hsv(image);


hue = hsvImage(:,:,1);
saturation = hsvImage(:,:,2);
value = hsvImage(:,:,3);

% Define thresholds for green color in HSV
hueThresholdLow = 0.25;
hueThresholdHigh = 0.40;
saturationThresholdLow = 0.3;
saturationThresholdHigh = 1.0;
valueThresholdLow = 0.2;
valueThresholdHigh = 0.9;

greenMask = (hue >= hueThresholdLow) & (hue <= hueThresholdHigh) & ...
            (saturation >= saturationThresholdLow) & (saturation <= saturationThresholdHigh) & ...
            (value >= valueThresholdLow) & (value <= valueThresholdHigh);


greenMask = imclose(greenMask, strel('rectangle', [20, 20]));
greenMask = imopen(greenMask, strel('rectangle', [5, 5]));
greenMask = imfill(greenMask, 'holes');


connectedComponents = bwconncomp(greenMask);


stats = regionprops(connectedComponents, 'BoundingBox', 'Area');
stats2 = stats(1);

minAreaThreshold = 1500;


expansionAmountX = 10; 
expansionAmountY = 25; 

stats = stats([stats.Area] >= minAreaThreshold);
% Sort the rectangles by (y, x) coordinates of the top-left corner
% Each element of stats contains a BoundingBox, which is a 4-element vector:
% [x, y, width, height]
% Initialize an empty matrix to store the x, y coordinates
coordinatesMatrix = [];
for k = 1 : length(stats)
    x = stats(k).BoundingBox(1); 
    y = stats(k).BoundingBox(2); 
    
    coordinatesMatrix = [coordinatesMatrix; x, y];
end


centers = coordinatesMatrix;

x_threshold = 15;

sorted_by_x = sortrows(centers, 1);

columns = {};
current_column = sorted_by_x(1, :);

for i = 2:size(sorted_by_x, 1)
    if abs(sorted_by_x(i, 1) - current_column(end, 1)) <= x_threshold
        current_column = [current_column; sorted_by_x(i, :)];
    else
        columns{end+1} = current_column;
        current_column = sorted_by_x(i, :);
    end
end
columns{end+1} = current_column; 

for i = 1:length(columns)
    columns{i} = sortrows(columns{i}, 2);
end

column_sorted = vertcat(columns{:});


disp('Column-wise sorted coordinates:');
disp(column_sorted);

[isMatch, indices] = ismember(column_sorted, centers, 'rows');

stats = stats(indices);
cornersArray1 = [];
cornersArray2 = [];
cornersArray = [];
counter = 1;

imshow(image);
hold on;

for k = 1 : length(stats)
    
    if stats(k).Area >= minAreaThreshold
        bbox = stats(k).BoundingBox;
        
       expandedBBox = [bbox(1) - expansionAmountX, bbox(2) - expansionAmountY, ...
                bbox(3) + 2 * expansionAmountX, bbox(4) + 2 * expansionAmountY];
        
        expandedBBox(1) = max(expandedBBox(1), 1);
        expandedBBox(2) = max(expandedBBox(2), 1);
        expandedBBox(3) = min(expandedBBox(3), size(image, 2) - expandedBBox(1));
        expandedBBox(4) = min(expandedBBox(4), size(image, 1) - expandedBBox(2));
        
        x1 = expandedBBox(1);
        y1 = expandedBBox(2);
        x2 = x1 + expandedBBox(3);
        y2 = y1 + expandedBBox(4);
        
        cornersArray1 = [cornersArray1; x1, y1; x1 ,y2];
        cornersArray2 = [cornersArray2; x2, y1; x2, y2];
        if counter==10
            counter = 0;
            cornersArray = [cornersArray;cornersArray1;cornersArray2];
            cornersArray1 = [];
            cornersArray2 = [];
        end
        counter = counter +1;
        rectangle('Position', expandedBBox, 'EdgeColor', 'r', 'LineWidth', 2);
        % Display the number inside each rectangle
        rectangleCenterX = (x1 + x2) / 2;
        rectangleCenterY = (y1 + y2) / 2;
        % text(rectangleCenterX, rectangleCenterY, num2str(k), 'Color', 'r', 'FontSize', 12, 'HorizontalAlignment', 'Center');
    end
end

hold off;

coordinates = cornersArray;
coordinates = round(cornersArray);

save('point2.txt', 'coordinates', '-ascii');

fileID = fopen('point2.txt', 'w');


for i = 1:size(coordinates, 1)
    fprintf(fileID, '%d %d\n', coordinates(i, 1), coordinates(i, 2));
end

fclose(fileID);

