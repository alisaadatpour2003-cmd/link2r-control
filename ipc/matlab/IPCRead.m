function [tag,data,time]=IPCRead(mem)
buffSize=mem.Data(1);
buff=3;
readPointer=mem.Data(2);
writePointer=mem.Data(3);
N=writePointer-readPointer;
if N<0
    Y=zeros((N+buffSize)*3,1);
    Y(1:(buffSize-readPointer)*3)=mem.Data(buff+readPointer*3+1:buff+buffSize*3);
    Y((buffSize-readPointer)*3+1:end)=mem.Data(buff+0*3+1:buff+writePointer*3);
    X = reshape(Y, 3, [])';
    tag = X(:,1);
    data = X(:,2);
    time = X(:,3);
elseif N>0
    Y=mem.Data(buff+readPointer*3+1:buff+writePointer*3);
    X = reshape(Y, 3, [])';
    tag = X(:,1);
    data = X(:,2);
    time = X(:,3);
end
mem.Data(2)=writePointer;
end

% header structure
% 1: buffSize
% 2: readPointer
% 3: writePointer
