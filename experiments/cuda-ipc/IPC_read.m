clear logFile
fileSize=100*1024*1024;
temp_path = tempdir;
filename = fullfile(temp_path, 'shared_log.dat');
fid = fopen(filename, 'w');
fwrite(fid, zeros(1, fileSize, 'uint8'), 'uint8');
fclose(fid);
pause(0.1);
logFile = memmapfile(filename, ...
    'Format', 'uint8', ...
    'Repeat', fileSize, ...
    'Writable', true);
clear ans fid filename temp_path fileSize
LogTimer = timer( ...
        'ExecutionMode', 'fixedDelay', ...
        'Period', 0.1, ...
        'BusyMode', 'drop', ...
        'TimerFcn', @(~,~) readSharedLog(logFile), ...
        'Name', 'LogTimer');
start(LogTimer);

function readSharedLog(mem)
try
    requestRead=mem.Data(1);
    requestWrite=mem.Data(2);
    if ~requestRead, return; end
    ipcerror=0;
    threadCount=typecast(mem.Data(2+int32(1:4)),'int32');
    threadSize=typecast(mem.Data(6+int32(1:4)),'int32');
    requestName=strtok(char(mem.Data(10+int32(1:16)))', char(0));
    receivedNames = {};
    for treadId=1:threadCount
        ThreadHeader=26+(treadId-1)*threadSize;
        logCount=typecast(mem.Data(ThreadHeader+0+int32(1:4)),'int32');
        logRead=typecast(mem.Data(ThreadHeader+4+int32(1:4)),'int32');
        readPointer=typecast(mem.Data(ThreadHeader+8+int32(1:4)),'int32');
        writePointer=typecast(mem.Data(ThreadHeader+12+int32(1:4)),'int32');
        while logRead<logCount
            LogHeader=ThreadHeader+16+readPointer;
            name=strtok(char(mem.Data(LogHeader+0+int32(1:16)))', char(0));
            rows=typecast(mem.Data(LogHeader+16+int32(1:4)),'int32');
            cols=typecast(mem.Data(LogHeader+20+int32(1:4)),'int32');
            pages=typecast(mem.Data(LogHeader+24+int32(1:4)),'int32');
            type=typecast(mem.Data(LogHeader+28+int32(1:4)),'int32');
            typeString='single';
            if type==4
                typeString='single';
            elseif type==8
                typeString='double';
            elseif type==-4
                typeString='int32';
            elseif type==-8
                typeString='int64';
            elseif type==-1
                typeString='int8';
            end
            if (type==0)||(pages==0)||(cols==0)||(rows==0)||(isempty(name))
                ipcerror=1;
                mem.Data(1)=0;
            end
            if ~ismember(name, receivedNames)
                data = zeros(rows, cols, pages, threadCount, typeString);
                if type==-1
                    data = strtok(char(data),char(0));
                end
                assignin('base', name, data);
                receivedNames{end + 1} = name;
            end
            dataPointer=LogHeader+32;
            dataSize=rows*cols*pages*abs(type);
            data = reshape(typecast(mem.Data(dataPointer+int32(1:dataSize)) ...
                ,typeString),[rows, cols, pages]);
            if type==-1
                data = strtok(char(data),char(0));
            end
            assignin('base', 'data', data);
            if type==-1
                evalin('base', [name '(', num2str(treadId), ',:) = data;']);
            else
                evalin('base', [name '(:,:,:,', num2str(treadId), ') = data;']);
            end
            readPointer=readPointer+dataSize+32;
            mem.Data(ThreadHeader+8+int32(1:4))=typecast(readPointer, 'uint8');
            logRead=logRead+1;
            mem.Data(ThreadHeader+4+int32(1:4)) = typecast(logRead, 'uint8');
        end
    end
    mem.Data(1)=0;
    requestRead=mem.Data(1);
catch err
    disp("Error reading shared memory:");
    disp(err.message);
end
end

function StopLogTimer()
try
    stop(LogTimer);
    delete(LogTimer);
    clear LogTimer
catch
end
end
