clear mem1 mem2
BufferSize=10000;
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
mem1.Data(1)=BufferSize;
filename = fullfile(temp_path, 'mem2.dat');
fid = fopen(filename, 'w');
fwrite(fid, zeros(1, fileSize, 'double'), 'double');
fclose(fid);
pause(0.1);
mem2 = memmapfile(filename, ...
    'Format', 'double', ...
    'Repeat', fileSize, ...
    'Writable', true);
mem2.Data(1)=BufferSize;
clear ans Buff1 Buff2 BufferSize fid filename fileSize HeaderSize temp_path
