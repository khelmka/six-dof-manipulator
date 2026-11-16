clear, clc

% note: invoke `webcamlist' to list available webcams

address = "127.0.0.1";
port = 8888;

% we (matlab) are the server in this situation
% the client will request a centroid position every so often
% and we replay with an normalized device coordinate of the image frame
server = tcpserver(address, port);

disp("Server listening on 127.0.0.1:8888...");

while ~server.Connected()
    pause(0.05)
end
disp("Client connected!")

cam = webcam('Integrated Camera'); %open the camera

% x, y pair of normalized device coordinates
% ie. x, y E [-1, 1]
ndc = zeros([1, 2], "double");

while (server.Connected())
    RGB = snapshot(cam);

    viewportSize = size(RGB);
    halfViewportWidth = viewportSize(2) / 2.0;
    halfViewportHeight = viewportSize(1) / 2.0;

    % figure(1)
    % imshow(RGB) %original

    %%%%%%%%%%%%%% FROM colorThresholder %%%%%%%%%%%%%%%%%%
    
    % I used the Matlab app colorThresholder to find the points for my mask, which is red
    % Convert RGB image to chosen color space
    I = rgb2hsv(RGB);

    % Define thresholds for channel 1 based on histogram settings
    channel1Min = 0.694;
    channel1Max = 0.000;
    % Define thresholds for channel 2 based on histogram settings
    channel2Min = 0.059;
    channel2Max = 1.000;
    % Define thresholds for channel 3 based on histogram settings
    channel3Min = 0.141;
    channel3Max = 0.882;

    % Create mask based on chosen histogram thresholds
    sliderBW = ( (I(:,:,1) >= channel1Min) | (I(:,:,1) <= channel1Max) ) & ...
        (I(:,:,2) >= channel2Min ) & (I(:,:,2) <= channel2Max) & ...
        (I(:,:,3) >= channel3Min ) & (I(:,:,3) <= channel3Max);
    BW = sliderBW;

    % Initialize output masked image based on input image.
    maskedRGBImage = RGB;

    % Set background pixels where BW is false to zero.
    maskedRGBImage(repmat(~BW,[1 1 3])) = 0;

    %%%%%%%%%%%%% END FROM colorThresholder %%%%%%%%%%%%%%%%

    % figure(2);clf;
    % imshow(maskedRGBImage)
    %https://www.mathworks.com/help/images/ref/bwconncomp.html is easier.
    connectedComponents = bwconncomp(sliderBW);

    stats = regionprops(connectedComponents ,'Centroid','Area');
    centroids = cat(1,stats.Centroid);

    areas = cat(1,stats.Area);

    % figure(3);clf;
    % imshow(double(sliderBW))
    % hold on

    center = zeros([1, 2]);

    try
        [~,ind] = max(areas); % find the largest connected component

        x = centroids(ind,1);
        y = centroids(ind,2);

        %plot(centroids(:,1),centroids(:,2),'b*')
        % for i = 1:numel(areas) % this shows all the spots
        % text(centroids(i,1),centroids(i,2),num2str(areas(i) ),'color','r')
        % end
        plot(centroids(ind,1),centroids(ind,2),'m*','markersize',32)
        % put a star on the largest connected component.
        % This is where you should aim your robot.

        ndc(1) = (x - halfViewportWidth) / (halfViewportWidth);
        ndc(2) = -(y - halfViewportHeight) / (halfViewportHeight);
    catch exception
        % use nan as a marker of bad data
        ndc = nan([1, 2], "double");
    end

    if (server.Connected() && (server.NumBytesAvailable > 0))
        data = read(server, 1, "uint8");
        disp("Received request for data!");
        disp(ndc);

        % write two NDC doubles: [x, y]
        write(server, ndc, "double");
    end
end

close all