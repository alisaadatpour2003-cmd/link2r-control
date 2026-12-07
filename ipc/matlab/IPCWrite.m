function IPCWrite(tag,data,time,mem)
X = [tag, data, time];      % Combine them into a matrix (n x 3)
Y = reshape(X.', [], 1);  % Transpose then reshape into a single column
buffSize=mem.Data(1);
N=length(data);
if N>buffSize
    N=buffSize;
end
buff=3;
writePointer=mem.Data(3);
M=min(buffSize-writePointer,N);
Q=N-M;
mem.Data(buff+(writePointer)*3+1:buff+(writePointer+M)*3)=Y((0)*3+1:(M)*3);
if Q>0
    mem.Data(buff+(0)*3+1:buff+(Q)*3)=Y((M)*3+1:end);
end
writePointer=writePointer+N;
if writePointer>=buffSize
    writePointer=writePointer-buffSize;
end
mem.Data(3)=writePointer;
end


% header structure
% 1: buffSize
% 2: readPointer
% 3: writePointer
