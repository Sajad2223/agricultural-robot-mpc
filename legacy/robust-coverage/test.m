% Load and display the image
img = imread('Big_ARG.jpg'); % Replace with your image file
imshow(img);
hold on; % Hold the image so we can add markers on it

% Initialize a counter for the points
counter = 1;

% Open a .txt file to save the coordinates
fileID = fopen('clicked_points.txt', 'w'); % Writes to a file named "clicked_points.txt"
% fprintf(fileID, '%s\t%s\n', 'X', 'Y'); % Add headers for clarity

% Set up an infinite loop to capture multiple clicks
disp('Click on the image. Press Enter in the command window to stop.');

while true
    % Get the (x, y) coordinates from a mouse click
    [x, y, button] = ginput(1); 
    
    % Exit the loop if Enter or Esc is pressed (button will be empty)
    if isempty(button)
        disp('Exiting...');
        break;
    end
    
    % Plot a fully red circle at the clicked point
    fillCircle = fill(x + 8*cos(0:pi/50:2*pi), y + 8*sin(0:pi/50:2*pi), 'r');
    
    % Add black number text in the center of the red circle
    text(x, y, num2str(counter), 'HorizontalAlignment', 'center', ...
         'VerticalAlignment', 'middle', 'Color', 'black', ...
         'FontSize', 10, 'FontWeight', 'bold');
    
    % Save the coordinates to the .txt file
    fprintf(fileID, '%.0f\t%.0f\n', x, y);
    
    % Increment the counter
    counter = counter + 1;
end

% Close the file when done
fclose(fileID);

hold off;