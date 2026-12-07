%for each motor

current_command_1=1;
current_feedback_1=2;
speed_feedback_1=3;
position_command_1=4;

current_command_2=5;
current_feedback_2=6;
speed_feedback_2=7;
position_command_2=8;


clear mem1 mem2
BufferSize=20;
HeaderSize=3;
fileSize=BufferSize*3+HeaderSize;
temp_path = tempdir;
filename = fullfile(temp_path, 'mem1.dat');
fid = fopen(filename, 'w');
fwrite(fid, zeros(1, fileSize, 'double'), 'double');
fclose(fid);
pause(0.1);
mem1 = memmapfile(filename, ...
    'Format', 'double', ...
    'Repeat', fileSize, ...
    'Writable', true);


tag=(1:8)';

t_s=linspace (0,1,8).';
data_pos = sin(2*pi*t_s);

time = now +t_s/86400;
tag_pos = repmat(position_command_1,8,1);

mem1.Data(1)=BufferSize;
mem1.Data(2)=0;
mem1.Data(3)=0;

IPCWrite(tag_pos,data_pos,time,mem1);
