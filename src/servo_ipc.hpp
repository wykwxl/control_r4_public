// 功能与用途：实现电机常驻后台的非阻塞本地通信与独占锁，供命令端查询状态和提交控制请求。
#pragma once
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <optional>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace servo_ipc {
// Local, private, atomic datagrams. All reads and replies are nonblocking, so
// an absent/slow client cannot interrupt the motor's continuous command loop.
class Server {
public:
    struct Request {
        std::string text;
        sockaddr_un peer{};
        socklen_t length=sizeof(peer);
    };
    explicit Server(const std::string& path):path_(path) {
        if(path.empty())return;
        try {
            sockaddr_un address{};address.sun_family=AF_UNIX;
            if(path.size()>=sizeof(address.sun_path))throw std::runtime_error("常驻控制socket路径过长");
            std::memcpy(address.sun_path,path.c_str(),path.size()+1);
            lock_=::open((path+".lock").c_str(),O_CREAT|O_WRONLY|O_CLOEXEC|O_NOFOLLOW,0600);
            if(lock_<0||::flock(lock_,LOCK_EX|LOCK_NB)!=0)
                throw std::runtime_error("常驻控制socket已被其他进程占用");
            struct stat prior{};
            if(::lstat(path.c_str(),&prior)==0) {
                if(!S_ISSOCK(prior.st_mode))throw std::runtime_error("socket路径存在非socket文件");
                if(::unlink(path.c_str())!=0)throw std::runtime_error("无法清理失效socket");
            } else if(errno!=ENOENT)throw std::runtime_error("无法读取socket路径");
            fd_=::socket(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
            if(fd_<0||::bind(fd_,reinterpret_cast<sockaddr*>(&address),sizeof(address))!=0)
                throw std::runtime_error("无法绑定常驻控制socket："+std::string(std::strerror(errno)));
            bound_=true;
            if(::chmod(path.c_str(),0600)!=0)throw std::runtime_error("无法设置socket权限");
        } catch(...) {close();throw;}
    }
    ~Server() {close();}
    Server(const Server&)=delete;
    Server& operator=(const Server&)=delete;
    bool enabled()const {return fd_>=0;}
    std::optional<Request> receive() {
        if(fd_<0)return {};
        Request r;char buffer[257];
        const ssize_t n=::recvfrom(fd_,buffer,sizeof(buffer),0,
            reinterpret_cast<sockaddr*>(&r.peer),&r.length);
        if(n<0) {
            if(errno==EAGAIN||errno==EWOULDBLOCK||errno==EINTR)return {};
            throw std::runtime_error("常驻控制socket读取失败");
        }
        if(n>256) {reply(r,"ERR 指令过长");return {};}
        r.text.assign(buffer,static_cast<std::size_t>(n));
        return r;
    }
    void reply(const Request& r,const std::string& text) noexcept {
        if(fd_>=0&&r.length>sizeof(sa_family_t))
            (void)::sendto(fd_,text.data(),text.size(),MSG_DONTWAIT|MSG_NOSIGNAL,
                          reinterpret_cast<const sockaddr*>(&r.peer),r.length);
    }
private:
    void close()noexcept {
        if(fd_>=0)::close(fd_);
        fd_=-1;
        if(bound_)::unlink(path_.c_str());
        bound_=false;
        if(lock_>=0)::close(lock_);
        lock_=-1;
    }
    std::string path_;int fd_=-1,lock_=-1;bool bound_=false;
};
} // namespace servo_ipc

