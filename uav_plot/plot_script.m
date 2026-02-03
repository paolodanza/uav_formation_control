clear all
close all
clc
load("workspace_muro/merged_path.mat")
load("workspace_muro.mat")
% Create the UAV scenario.
scene = uavScenario(UpdateRate=10,ReferenceLocation=[75 -46 20]);
% Add a ground plane.
color.Gray = 0.651*ones(1,3);
color.Green = [0.3922 0.8314 0.0745];
color.Red = [1 0 0];
% addMesh(scene,"polygon",{[-250 -150; 200 -150; 200 180; -250 180],[-4 -3.9]},color.Gray)
% % Crea un cubo con base 30x30m e altezza 10m, partendo da (0,0)
cubeFootprint = [-2 -10;
                 20 -10;
                 20 10;
                 -2 10];

addMesh(scene, "polygon", {cubeFootprint, [-5 -4]}, color.Gray);

% Load building polygons.
% load("buildingData.mat");

% Add sets of polygons as extruded meshes with varying heights from 10-30.
% addMesh(scene,"polygon",{buildingData{1}(1:4,:),[0 30]},color.Green)
% addMesh(scene,"polygon",{buildingData{2}(2:5,:),[0 30]},color.Green)
% addMesh(scene,"polygon",{buildingData{3}(2:10,:),[0 30]},color.Green)
% addMesh(scene,"polygon",{buildingData{4}(2:9,:),[0 30]},color.Green)
% addMesh(scene,"polygon",{buildingData{5}(1:end-1,:),[0 30]},color.Green)
% addMesh(scene,"polygon",{buildingData{6}(1:end-1,:),[0 15]},color.Green)
% addMesh(scene,"polygon",{buildingData{7}(1:end-1,:),[0 30]},color.Green)
% addMesh(scene,"polygon",{buildingData{8}(2:end-1,:),[0 10]},color.Green)
% addMesh(scene,"polygon",{buildingData{9}(1:end-1,:),[0 15]},color.Green)
% addMesh(scene,"polygon",{buildingData{10}(1:end-1,:),[0 30]},color.Green)
% addMesh(scene,"polygon",{buildingData{11}(1:end-2,:),[0 30]},color.Red)
obstacle_side = 1;
for i=1:length(obstacles(:,1))
    obstacleFootprint = [obstacles(i,1)-obstacle_side/2 obstacles(i,2)-obstacle_side/2;
                           obstacles(i,1)-obstacle_side/2 obstacles(i,2)+obstacle_side/2;
                           obstacles(i,1)+obstacle_side/2 obstacles(i,2)+obstacle_side/2;
                           obstacles(i,1)+obstacle_side/2 obstacles(i,2)-obstacle_side/2];
    addMesh(scene,"polygon",{obstacleFootprint,[obstacles(i,3)-obstacle_side/2 obstacles(i,3)+obstacle_side/2]},color.Green)
end
% targetFootprint = [x_target(1)-obstacle_side/2 x_target(2)-obstacle_side/2;
%                        x_target(1)-obstacle_side/2 x_target(2)+obstacle_side/2;
%                        x_target(1)+obstacle_side/2 x_target(2)+obstacle_side/2;
%                        x_target(1)+obstacle_side/2 x_target(2)-obstacle_side/2];
% addMesh(scene,"polygon",{targetFootprint,[x_target(3)-obstacle_side/2 x_target(3)+obstacle_side/2]},[0 0 1])

% Parametri
radius = obstacle_side / 2;   % Raggio del cilindro, equivalente al lato/2 del quadrato
nPoints = 50;                 % Numero di punti per approssimare il cerchio
% Genera i punti del cerchio attorno a x_target(1:2)
theta = linspace(0, 2*pi, nPoints);
circleX = x_target(1) + radius * cos(theta);
circleY = x_target(2) + radius * sin(theta);
% Crea il "footprint" cilindrico
cylinderFootprint = [circleX', circleY'];
% Aggiungi il cilindro alla scena
addMesh(scene, "polygon", {cylinderFootprint, [x_target(3)-radius, x_target(3)+radius]}, [0 0 1]);  % colore blu

% Show the scenario.
% xlim([-10 30])
% ylim([-10 30])
% zlim([-10 10]) 

% xlim([-10 30])
% ylim([-10 30])
% zlim([-10 10]) 
show3D(scene);
% load("flightData.mat")


% Set up platform
% plat = uavPlatform("UAV",scene,ReferenceFrame="NED", ...
%     InitialPosition=position(:,:,1),InitialOrientation=eul2quat(orientation(:,:,1)));
plat1 = uavPlatform("UAV1",scene,ReferenceFrame="NED", ...
    InitialPosition=real_traj1_permute(:,:,1),InitialOrientation=eul2quat(orient_permute(:,:,1)));
plat2 = uavPlatform("UAV2",scene,ReferenceFrame="NED", ...
    InitialPosition=real_traj2_permute(:,:,1),InitialOrientation=eul2quat(orient_permute(:,:,1)));
plat3 = uavPlatform("UAV3",scene,ReferenceFrame="NED", ...
    InitialPosition=real_traj3_permute(:,:,1),InitialOrientation=eul2quat(orient_permute(:,:,1)));

% Set up platform mesh. Add a rotation to orient the mesh to the UAV body frame.
updateMesh(plat1,"quadrotor",{2},color.Red,[0 0 0],eul2quat([0 0 pi]))
updateMesh(plat2,"quadrotor",{2},color.Green,[0 0 0],eul2quat([0 0 pi]))
updateMesh(plat3,"quadrotor",{2},[0 0.4470 0.7410],[0 0 0],eul2quat([0 0 pi]))

lidarmodel1 = uavLidarPointCloudGenerator(AzimuthResolution=0.3324099,...
    ElevationLimits=[-20 20],ElevationResolution=1.25,...
    MaxRange=90,UpdateRate=10,HasOrganizedOutput=true);
lidarmodel2 = uavLidarPointCloudGenerator(AzimuthResolution=0.3324099,...
    ElevationLimits=[-20 20],ElevationResolution=1.25,...
    MaxRange=90,UpdateRate=10,HasOrganizedOutput=true);
lidarmodel3 = uavLidarPointCloudGenerator(AzimuthResolution=0.3324099,...
    ElevationLimits=[-20 20],ElevationResolution=1.25,...
    MaxRange=90,UpdateRate=10,HasOrganizedOutput=true);

lidar1 = uavSensor("Lidar1",plat1,lidarmodel1,MountingLocation=[0,0,-1]);
lidar2 = uavSensor("Lidar2",plat2,lidarmodel2,MountingLocation=[0,0,-1]);
lidar3 = uavSensor("Lidar3",plat3,lidarmodel3,MountingLocation=[0,0,-1]);

[ax,plotFrames] = show3D(scene);

% xlim([-10 30])
% ylim([-10 30])
% zlim([-10 10])
% view([-110 30])
% axis equal
view(ax,[-117 35])
hold on

% traj = plot3(nan,nan,nan,Color=[1 1 1],LineWidth=2);
% traj.XDataSource = "position(:,2,1:idx+1)";
% traj.YDataSource = "position(:,1,1:idx+1)";
% traj.ZDataSource = "-position(:,3,1:idx+1)";
traj1 = plot3(nan,nan,nan,Color=[0 0 0],LineWidth=2);
traj1.XDataSource = "real_traj1_permute(:,1,1:idx+1)";
traj1.YDataSource = "real_traj1_permute(:,2,1:idx+1)";
traj1.ZDataSource = "real_traj1_permute(:,3,1:idx+1)";

traj2 = plot3(nan,nan,nan,Color=[0 0 0],LineWidth=2);
traj2.XDataSource = "real_traj2_permute(:,1,1:idx+1)";
traj2.YDataSource = "real_traj2_permute(:,2,1:idx+1)";
traj2.ZDataSource = "real_traj2_permute(:,3,1:idx+1)";

traj3 = plot3(nan,nan,nan,Color=[0 0 0],LineWidth=2);
traj3.XDataSource = "real_traj3_permute(:,1,1:idx+1)";
traj3.YDataSource = "real_traj3_permute(:,2,1:idx+1)";
traj3.ZDataSource = "real_traj3_permute(:,3,1:idx+1)";

colormap("jet")
pt = pointCloud(nan(1,1,3));
% scatterplot = scatter3(nan,nan,nan,1,[0.3020 0.7451 0.9333],...
%     Parent=plotFrames.UAV.Lidar);
% scatterplot.XDataSource = "reshape(pt.Location(:,:,2),[],1)";
% scatterplot.YDataSource = "reshape(pt.Location(:,:,1),[],1)";
% scatterplot.ZDataSource = "-reshape(pt.Location(:,:,3),[],1)";
% scatterplot.CDataSource = "reshape(pt.Location(:,:,3),[],1) - min(reshape(pt.Location(:,:,3),[],1))";

% setup(scene)
% for idx = 0:size(position, 3)-1
%     [isupdated,lidarSampleTime, pt] = read(lidar);
%     if isupdated
%         % Use fast update to move platform visualization frames.
%         show3D(scene,"Time",lidarSampleTime,FastUpdate=true,Parent=ax);
%         % Refresh all plot data and visualize.
%         refreshdata
%         drawnow limitrate
%     end
%     % Advance scene simulation time and move platform.
%     advance(scene);
%     move(plat,[position(:,:,idx+1),zeros(1,6),eul2quat(orientation(:,:,idx+1)),zeros(1,3)])
%     % Update all sensors in the scene.
%     updateSensors(scene)
% end
% hold off
setup(scene)
for idx = 0:size(real_traj1_permute, 3)-1
    [isupdated1,lidarSampleTime, pt] = read(lidar1);
    [isupdated2,lidarSampleTime, pt] = read(lidar2);
    [isupdated3,lidarSampleTime, pt] = read(lidar3);
    if  or(or(isupdated1,isupdated2),isupdated3)
        % Use fast update to move platform visualization frames.
        show3D(scene,"Time",lidarSampleTime,FastUpdate=true,Parent=ax);
        % Refresh all plot data and visualize.
        refreshdata
        drawnow limitrate
    end
    % Advance scene simulation time and move platform.
    advance(scene);
    h1 = [real_traj1_permute(:,2,idx+1), real_traj1_permute(:,1,idx+1), -real_traj1_permute(:,3,idx+1)];
    h2 = [real_traj2_permute(:,2,idx+1), real_traj2_permute(:,1,idx+1), -real_traj2_permute(:,3,idx+1)];
    h3 = [real_traj3_permute(:,2,idx+1), real_traj3_permute(:,1,idx+1), -real_traj3_permute(:,3,idx+1)];
    move(plat1,[h1,zeros(1,6),eul2quat(orient_permute(:,:,idx+1)),zeros(1,3)])
    move(plat2,[h2,zeros(1,6),eul2quat(orient_permute(:,:,idx+1)),zeros(1,3)])
    move(plat3,[h3,zeros(1,6),eul2quat(orient_permute(:,:,idx+1)),zeros(1,3)])
    
    %Update all sensors in the scene.
    updateSensors(scene)
end
hold off