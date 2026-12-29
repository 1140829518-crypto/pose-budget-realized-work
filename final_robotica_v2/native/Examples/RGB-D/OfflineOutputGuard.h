#ifndef BSRW_OFFLINE_OUTPUT_GUARD_H
#define BSRW_OFFLINE_OUTPUT_GUARD_H

#include <cerrno>
#include <fcntl.h>
#include <map>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

// Isolated OFF/COUNT_ONLY candidate only. Same-UID malicious directory moves
// still require an external process/UID boundary; see Stage7 threat model.
class OfflineOutputGuard {
public:
    OfflineOutputGuard():root_fd_(-1),run_fd_(-1),root_dev_(0),run_dev_(0),root_ino_(0),run_ino_(0){}
    ~OfflineOutputGuard(){
        for(const auto& item:csv_fds_) ::close(item.second);
        if(run_fd_>=0) ::close(run_fd_);
        if(root_fd_>=0) ::close(root_fd_);
    }
    OfflineOutputGuard(const OfflineOutputGuard&)=delete;
    OfflineOutputGuard& operator=(const OfflineOutputGuard&)=delete;

    bool Prepare(const std::string& root,const std::string& requested,
                 std::string& fd_path,std::string& error){
        if(root_fd_>=0||run_fd_>=0){error="guard already used";return false;}
        if(root.empty()||root[0]!='/'||root.back()=='/'||
           requested.size()<=root.size()+1||requested.compare(0,root.size(),root)!=0||
           requested[root.size()]!='/'){
            error="output must be an immediate child of fixed root";return false;
        }
        run_id_=requested.substr(root.size()+1);
        if(!ValidComponent(run_id_)){error="invalid run ID";return false;}
        root_path_=root;
        root_fd_=OpenDirectoryChain(root_path_);
        struct stat root_st;
        if(root_fd_<0||::fstat(root_fd_,&root_st)!=0||!SafeDirectory(root_st)){
            error="root missing, linked, or unsafe";return false;
        }
        root_dev_=root_st.st_dev;root_ino_=root_st.st_ino;
        if(::mkdirat(root_fd_,run_id_.c_str(),0700)!=0){
            error="run directory exists or cannot be created";return false;
        }
        struct stat name_st,fd_st;
        if(::fstatat(root_fd_,run_id_.c_str(),&name_st,AT_SYMLINK_NOFOLLOW)!=0||
           !SafeDirectory(name_st)){
            error="created run directory unsafe";return false;
        }
        run_fd_=::openat(root_fd_,run_id_.c_str(),
                         O_RDONLY|O_DIRECTORY|O_NOFOLLOW|O_CLOEXEC);
        if(run_fd_<0||::fstat(run_fd_,&fd_st)!=0||!SafeDirectory(fd_st)||
           !SameObject(name_st,fd_st)){
            error="run directory replaced before descriptor capture";return false;
        }
        run_dev_=fd_st.st_dev;run_ino_=fd_st.st_ino;
        if(!StillBound(error)) return false;
        if(::fsync(root_fd_)!=0){error="root directory sync failed";return false;}
        fd_path=std::string("/proc/self/fd/")+std::to_string(run_fd_);
        return true;
    }

    bool StillBound(std::string& error) const {
        if(root_fd_<0||run_fd_<0){error="guard not prepared";return false;}
        const int fresh=OpenDirectoryChain(root_path_);
        if(fresh<0){error="root canonical path changed";return false;}
        struct stat root_st,run_st,name_st;
        const bool root_ok=::fstat(fresh,&root_st)==0&&SafeDirectory(root_st)&&
             root_st.st_dev==root_dev_&&root_st.st_ino==root_ino_;
        ::close(fresh);
        if(!root_ok||::fstat(root_fd_,&root_st)!=0||
           root_st.st_dev!=root_dev_||root_st.st_ino!=root_ino_||
           ::fstat(run_fd_,&run_st)!=0||!SafeDirectory(run_st)||
           run_st.st_dev!=run_dev_||run_st.st_ino!=run_ino_||
           ::fstatat(root_fd_,run_id_.c_str(),&name_st,AT_SYMLINK_NOFOLLOW)!=0||
           !SameObject(run_st,name_st)){
            error="output directory name or inode changed";return false;
        }
        return true;
    }

    bool WriteExclusive(const std::string& name,const std::string& data,
                        std::string& error){
        if(!ValidFilename(name)||csv_fds_.count(name)!=0||!StillBound(error)){
            if(error.empty()) error="invalid or already-open output name";
            return false;
        }
        const int fd=::openat(run_fd_,name.c_str(),
                             O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
        if(fd<0){error="output exists or cannot be created";return false;}
        struct stat st;
        bool ok=::fstat(fd,&st)==0&&S_ISREG(st.st_mode)&&
                st.st_uid==::geteuid()&&st.st_nlink==1&&(st.st_mode&0077)==0;
        if(ok) ok=WriteAll(fd,data.data(),data.size());
        if(ok) ok=::fsync(fd)==0&&FileNameMatches(fd,name);
        if(::close(fd)!=0) ok=false;
        if(ok) ok=::fsync(run_fd_)==0&&StillBound(error);
        if(!ok&&error.empty()) error="write or identity validation failed; partial file retained";
        return ok;
    }

    bool AppendCsv(const std::string& name,const std::string& header,
                   const std::string& row,std::string& error){
        if(!ValidFilename(name)||!StillBound(error)){
            if(error.empty()) error="invalid CSV name";
            return false;
        }
        auto found=csv_fds_.find(name);
        const bool first=found==csv_fds_.end();
        int fd=-1;
        if(first){
            fd=::openat(run_fd_,name.c_str(),
                        O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
            if(fd<0){error="CSV output exists or cannot be created";return false;}
            csv_fds_[name]=fd;
        }else fd=found->second;
        struct stat st;
        bool ok=::fstat(fd,&st)==0&&S_ISREG(st.st_mode)&&st.st_uid==::geteuid()&&
                st.st_nlink==1&&(st.st_mode&0077)==0&&FileNameMatches(fd,name);
        if(ok&&first) ok=WriteAll(fd,header.data(),header.size())&&WriteAll(fd,"\n",1);
        if(ok) ok=WriteAll(fd,row.data(),row.size())&&WriteAll(fd,"\n",1);
        if(ok) ok=::fsync(fd)==0&&FileNameMatches(fd,name)&&
                  ::fsync(run_fd_)==0&&StillBound(error);
        if(!ok&&error.empty()) error="CSV append or identity validation failed; partial file retained";
        return ok;
    }

    bool RegularNonempty(const char* name) const {
        if(!name||!ValidFilename(name)) return false;
        std::string error;
        if(!StillBound(error)) return false;
        struct stat st;
        return ::fstatat(run_fd_,name,&st,AT_SYMLINK_NOFOLLOW)==0&&
               S_ISREG(st.st_mode)&&st.st_size>0&&st.st_uid==::geteuid()&&st.st_nlink==1;
    }

    bool ReadSmallFile(const std::string& name,std::string& content,
                       std::string& error) const {
        if(!ValidFilename(name)||!StillBound(error)) return false;
        const int fd=::openat(run_fd_,name.c_str(),O_RDONLY|O_NOFOLLOW|O_CLOEXEC);
        if(fd<0){error="required output cannot be opened safely";return false;}
        struct stat st;
        bool ok=::fstat(fd,&st)==0&&S_ISREG(st.st_mode)&&st.st_uid==::geteuid()&&
                st.st_nlink==1&&st.st_size>=0&&st.st_size<=4096&&
                FileNameMatches(fd,name);
        if(ok){
            content.clear();
            char buffer[512];
            for(;;){
                const ssize_t n=::read(fd,buffer,sizeof(buffer));
                if(n<0&&errno==EINTR) continue;
                if(n<0){ok=false;break;}
                if(n==0) break;
                content.append(buffer,static_cast<std::size_t>(n));
                if(content.size()>4096){ok=false;break;}
            }
        }
        if(ok) ok=FileNameMatches(fd,name);
        ::close(fd);
        if(ok) ok=StillBound(error);
        if(!ok&&error.empty()) error="required output identity or content changed";
        return ok;
    }

private:
    static bool AsciiAlnum(unsigned char c){
        return (c>='A'&&c<='Z')||(c>='a'&&c<='z')||(c>='0'&&c<='9');
    }
    static bool ValidComponent(const std::string& x){
        if(x.empty()||x.size()>80||x=="."||x=="..") return false;
        for(unsigned char c:x) if(!AsciiAlnum(c)&&c!='_'&&c!='-') return false;
        return true;
    }
    static bool ValidFilename(const std::string& x){
        if(x.empty()||x.size()>128||x=="."||x=="..") return false;
        for(unsigned char c:x) if(!AsciiAlnum(c)&&c!='_'&&c!='-'&&c!='.') return false;
        return true;
    }
    static bool SafeDirectory(const struct stat& st){
        return S_ISDIR(st.st_mode)&&st.st_uid==::geteuid()&&(st.st_mode&0077)==0;
    }
    static bool SameObject(const struct stat& a,const struct stat& b){
        return a.st_dev==b.st_dev&&a.st_ino==b.st_ino&&S_ISDIR(a.st_mode)&&S_ISDIR(b.st_mode);
    }
    static int OpenDirectoryChain(const std::string& path){
        if(path.empty()||path[0]!='/'||path.back()=='/') return -1;
        int current=::open("/",O_RDONLY|O_DIRECTORY|O_CLOEXEC);
        if(current<0) return -1;
        std::size_t pos=1;
        while(pos<path.size()){
            const std::size_t slash=path.find('/',pos);
            const std::string part=path.substr(pos,slash==std::string::npos
                ?std::string::npos:slash-pos);
            if(!ValidComponent(part)){::close(current);return -1;}
            const int next=::openat(current,part.c_str(),
                                    O_RDONLY|O_DIRECTORY|O_NOFOLLOW|O_CLOEXEC);
            ::close(current);
            if(next<0) return -1;
            current=next;
            if(slash==std::string::npos) break;
            pos=slash+1;
        }
        return current;
    }
    static bool WriteAll(int fd,const char* data,std::size_t size){
        while(size>0){
            const ssize_t n=::write(fd,data,size);
            if(n<0&&errno==EINTR) continue;
            if(n<=0) return false;
            data+=n;size-=static_cast<std::size_t>(n);
        }
        return true;
    }
    bool FileNameMatches(int fd,const std::string& name) const {
        struct stat a,b;
        return ::fstat(fd,&a)==0&&
               ::fstatat(run_fd_,name.c_str(),&b,AT_SYMLINK_NOFOLLOW)==0&&
               S_ISREG(b.st_mode)&&a.st_dev==b.st_dev&&a.st_ino==b.st_ino;
    }
    int root_fd_,run_fd_;
    dev_t root_dev_,run_dev_;
    ino_t root_ino_,run_ino_;
    std::string root_path_,run_id_;
    std::map<std::string,int> csv_fds_;
};
#endif
