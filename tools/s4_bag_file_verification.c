#define _GNU_SOURCE
/* D recorder only: verify complete native zstd SQLite bytes before removal.
 * No ROS hooks, socket changes, sensor/control calls or out-of-prefix mutation.
 * Build: cc -O2 -std=c11 -shared -fPIC ... -lcrypto -lzstd -ldl -pthread
 */
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <openssl/evp.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <zstd.h>

static pthread_mutex_t audit_lock=PTHREAD_MUTEX_INITIALIZER;
static __thread int nested=0;
static int (*next_remove)(const char *);
static int (*next_unlink)(const char *);

static void hex_digest(const unsigned char *data,char out[65]) {
    for (int i=0;i<32;i++)snprintf(out+2*i,3,"%02x",data[i]);
}
static int hash_file(const char *path,char hex[65],uint64_t *size) {
    FILE *file=fopen(path,"rb");if (!file)return 0;
    EVP_MD_CTX *ctx=EVP_MD_CTX_new();unsigned char block[131072],hash[32];
    int ok=ctx && EVP_DigestInit_ex(ctx,EVP_sha256(),NULL)==1;
    size_t count;*size=0;
    while(ok && (count=fread(block,1,sizeof(block),file))>0) {
        *size+=count;ok=EVP_DigestUpdate(ctx,block,count)==1;
    }
    ok=ok && !ferror(file) && EVP_DigestFinal_ex(ctx,hash,NULL)==1;
    fclose(file);EVP_MD_CTX_free(ctx);if(ok)hex_digest(hash,hex);return ok;
}
static int decoded_hash(const char *path,uint64_t bound,char hex[65],uint64_t *size) {
    FILE *file=fopen(path,"rb");if(!file)return 0;
    ZSTD_DStream *decoder=ZSTD_createDStream();EVP_MD_CTX *ctx=EVP_MD_CTX_new();
    unsigned char input[131072],output[131072],hash[32];size_t remaining=1,count;
    int ok=decoder && ctx && !ZSTD_isError(ZSTD_initDStream(decoder)) && EVP_DigestInit_ex(ctx,EVP_sha256(),NULL)==1;
    *size=0;
    while(ok && (count=fread(input,1,sizeof(input),file))>0) {
        ZSTD_inBuffer in={input,count,0};
        for(;;) {
            ZSTD_outBuffer out={output,sizeof(output),0};size_t before=in.pos;
            remaining=ZSTD_decompressStream(decoder,&out,&in);
            if(ZSTD_isError(remaining)){ok=0;break;}
            *size+=out.pos;
            if(*size>bound || EVP_DigestUpdate(ctx,output,out.pos)!=1){ok=0;break;}
            if(in.pos==in.size && (remaining==0 || out.pos<out.size))break;
            if(in.pos==before && out.pos==0){ok=0;break;}
        }
    }
    ok=ok && !ferror(file) && remaining==0 && *size==bound && EVP_DigestFinal_ex(ctx,hash,NULL)==1;
    fclose(file);ZSTD_freeDStream(decoder);EVP_MD_CTX_free(ctx);if(ok)hex_digest(hash,hex);return ok;
}
static int owned_sqlite(const char *path,char resolved[PATH_MAX]) {
    const char *directory=getenv("EDGENODE_D_NATIVE_BAG_DIRECTORY");
    const char *journal=getenv("EDGENODE_D_NATIVE_BAG_JOURNAL");
    if(!path || !directory || !journal || nested || !realpath(path,resolved))return 0;
    char root[PATH_MAX];if(!realpath(directory,root))return 0;
    size_t n=strlen(root),m=strlen(resolved);
    return m>n+5 && strncmp(root,resolved,n)==0 && resolved[n]=='/' && strcmp(resolved+m-4,".db3")==0;
}
static int verify_and_record(const char *path) {
    char source[65]={0},decoded[65]={0},archive_sha[65]={0},archive[PATH_MAX];
    uint64_t size=0,decoded_size=0,archive_size=0;struct stat info;
    int ok=snprintf(archive,sizeof(archive),"%s.zstd",path)<(int)sizeof(archive);
    ok=ok && stat(path,&info)==0 && info.st_size>0 && info.st_size<=256LL*1024*1024;
    ok=ok && hash_file(path,source,&size) && decoded_hash(archive,size,decoded,&decoded_size) && strcmp(source,decoded)==0 && hash_file(archive,archive_sha,&archive_size);
    const char *name=strrchr(path,'/');name=name?name+1:path;
    /* rosbag2 generated ASCII names only; avoid emitting ambiguous JSON. */
    for(const char *p=name;*p;p++)if(!((*p>='a'&&*p<='z')||(*p>='A'&&*p<='Z')||(*p>='0'&&*p<='9')||*p=='_'||*p=='.'||*p=='-'))ok=0;
    const char *journal=getenv("EDGENODE_D_NATIVE_BAG_JOURNAL");
    int fd=open(journal,O_WRONLY|O_CREAT|O_APPEND|O_CLOEXEC|O_NOFOLLOW,0644);
    if(fd<0)return 0;
    struct timespec now;clock_gettime(CLOCK_REALTIME,&now);
    char record[1200];int length=snprintf(record,sizeof(record),"{\"scope\":\"D_NATIVE_SQLITE_FULL_BYTE_VERIFY_BEFORE_INTERNAL_TEMP_REMOVAL\",\"source\":\"%s\",\"archive\":\"%s.zstd\",\"source_sha256\":\"%s\",\"decoded_sha256\":\"%s\",\"archive_sha256\":\"%s\",\"source_bytes\":%llu,\"decoded_bytes\":%llu,\"archive_bytes\":%llu,\"success\":%s,\"pid\":%d,\"utc_ns\":%lld}\n",name,name,source,decoded,archive_sha,(unsigned long long)size,(unsigned long long)decoded_size,(unsigned long long)archive_size,ok?"true":"false",getpid(),(long long)now.tv_sec*1000000000LL+now.tv_nsec);
    int logged=length>0 && length<(int)sizeof(record) && write(fd,record,(size_t)length)==length && fsync(fd)==0;
    close(fd);return ok && logged;
}
int remove(const char *path) {
    if(!next_remove)next_remove=dlsym(RTLD_NEXT,"remove");
    if(!next_remove){errno=ENOSYS;return -1;}
    char resolved[PATH_MAX];if(!owned_sqlite(path,resolved))return next_remove(path);
    pthread_mutex_lock(&audit_lock);nested=1;
    int ok=verify_and_record(resolved),result;
    if(ok)result=next_remove(path);else{errno=EIO;result=-1;}
    nested=0;pthread_mutex_unlock(&audit_lock);return result;
}
int unlink(const char *path) {
    if(!next_unlink)next_unlink=dlsym(RTLD_NEXT,"unlink");
    if(!next_unlink){errno=ENOSYS;return -1;}
    char resolved[PATH_MAX];if(!owned_sqlite(path,resolved))return next_unlink(path);
    pthread_mutex_lock(&audit_lock);nested=1;
    int ok=verify_and_record(resolved),result;
    if(ok)result=next_unlink(path);else{errno=EIO;result=-1;}
    nested=0;pthread_mutex_unlock(&audit_lock);return result;
}
