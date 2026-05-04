#include "socket.h"
using namespace std;
int tcp_socket(string adress,int port)//"192.168.59.1"
{
  //
  int client_sockfd;
  struct sockaddr_in remote_addr;
  memset(&remote_addr, 0, sizeof(remote_addr));
  remote_addr.sin_family=AF_INET;//设置为IP通信
  remote_addr.sin_addr.s_addr=inet_addr(adress.c_str());//服务器IP地址
  remote_addr.sin_port=htons(port);//服务器端口号

  //创建客户端套接字 IPv4 tcp
  if((client_sockfd=socket(PF_INET, SOCK_STREAM, 0))<0)
  {
    cout<<"socket error";
    return 1;
  }
  //绑定服务器网络地址
  if(connect(client_sockfd, (struct sockaddr*)&remote_addr, sizeof(struct sockaddr))<0)
  {
    cout<<"connect error";
    return 1;
  }
  cout<<"connected to server"<<endl;
  char recv_buf[BUFSIZ];//数据接收缓冲区
  strcpy(recv_buf, "Star 1;");
  int len = -1;
  while(len<= 0) {len=send(client_sockfd,recv_buf,strlen(recv_buf),0);}

  len=recv(client_sockfd,recv_buf,BUFSIZ,0);
  if(len > 0){
    recv_buf[len]='\0';
    cout<<"Received："<<recv_buf<<" ，Info Length："<<len<<endl;}
  return client_sockfd;
}

std::vector<std::string> split(std::string str,std::string pattern)
{
  std::string::size_type pos;
  std::vector<std::string> result;
  str+=pattern;//扩展字符串以方便操作
  int size=str.size();

  for(int i=0; i<size; i++)
  {
    pos=str.find(pattern,i);
    if(pos<size)
    {
      std::string s=str.substr(i,pos-i);
      result.push_back(s);
      i=pos+pattern.size()-1;
    }
  }
  return result;
}

