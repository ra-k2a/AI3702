#ifndef SOCKET_H_
#define SOCKET_H_
#include<iostream>
#include<cstring>
#include<unistd.h>
#include<sys/types.h>
#include<sys/socket.h>
#include<netinet/in.h>
#include<arpa/inet.h>
#include <vector>
int tcp_socket(std::string adress,int port);
std::vector<std::string> split(std::string str,std::string pattern);
#endif //
