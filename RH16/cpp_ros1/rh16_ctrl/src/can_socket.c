#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include "can_socket.h"




int sock = 0;                      // CAN 套接字
struct sockaddr_can addr;          // CAN 地址
struct ifreq ifr;                  // 网络接口请求


// 尝试绑定到给定接口；失败返回0
static u8_t try_bind_interface(int *psock, struct sockaddr_can *addr, struct ifreq *ifr, const char *can_interface)
{
    printf("Trying to bind to interface : %s\n",can_interface);// 获取接口索引

    strcpy(ifr->ifr_name, can_interface);
    if (ioctl(*psock, SIOCGIFINDEX, ifr) < 0)
    {
        return 0; // 不打印错误，容忍自动探测流程
    }

    addr->can_family = AF_CAN;
    addr->can_ifindex = ifr->ifr_ifindex;

    if (bind(*psock, (struct sockaddr *)addr, sizeof(*addr)) < 0)
    {
        printf("Bind failed for interface: %s\n", can_interface);
        return 0;
    }

    printf("CAN socket opened successfully on interface: %s\n", can_interface);
    return 1;
}

u8_t open_can_socket(int *psock, struct sockaddr_can *addr, struct ifreq *ifr,  const char *can_interface) 
{
    // 创建 SocketCAN 套接字
    if ((*psock = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) 
    {
        perror("Socket creation failed");
        return 0;
    }

    // 优先使用传入的接口，其次自动探测 can0..can3、slcan0..slcan3、vcan0
    const char *candidates[10] = {0};
    int idx = 0;
    if (can_interface && strlen(can_interface) > 0) candidates[idx++] = can_interface;
    candidates[idx++] = "can0"; candidates[idx++] = "can1"; candidates[idx++] = "can2"; candidates[idx++] = "can3";
    candidates[idx++] = "slcan0"; candidates[idx++] = "slcan1"; candidates[idx++] = "slcan2"; candidates[idx++] = "slcan3";
    candidates[idx++] = "vcan0";

    u8_t bound = 0;
    for (int i = 0; i < idx; ++i)
    {
        if (try_bind_interface(psock, addr, ifr, candidates[i])) { bound = 1; break; }
    }

    if (!bound)
    {
        perror("Bind failed for all CAN interfaces");
        return 0;
    }

    int flags = fcntl(*psock, F_GETFL, 0);
    fcntl(*psock, F_SETFL, flags | O_NONBLOCK);

    int buf_size;
    socklen_t len = sizeof(buf_size);
   
    // 获取接收缓冲区大小
    getsockopt(*psock, SOL_SOCKET, SO_RCVBUF, &buf_size, &len);
    printf("Receive buffer size: %d bytes\n", buf_size);

    // 获取发送缓冲区大小
    getsockopt(*psock, SOL_SOCKET, SO_SNDBUF, &buf_size, &len);
    printf("Send buffer size: %d bytes\n", buf_size);

    return 1;
}



u8_t send_can_message(int sock, u8_t id, u8_t *data, u8_t len ) 
{
    struct can_frame frame;

    // DLC 使用真实长度（最多8字节），与 ROS2 版本保持一致
    if (len > 8) len = 8;
    frame.can_id  = (id & CAN_SFF_MASK); // 标准11位ID
    frame.can_dlc = len;                 // 实际长度

    // 拷贝有效数据，剩余位置补0
    for (int i = 0; i < 8; i++)
    {
        frame.data[i] = (i < len) ? data[i] : 0x00;
    }

    // 调试打印发送内容
    printf("Sending CAN message: ID=0x%X,Len=%d,Data=", frame.can_id, frame.can_dlc);
    for (int i = 0; i < frame.can_dlc; ++i) printf("%02X ", frame.data[i]);
    printf("\n");

    // 发送 CAN 帧
    if (write(sock, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame)) 
    {
        perror("Write failed");
        return 0;
    }

    return 1;
}




u8_t receive_can_message(int sock, struct can_frame *frame ) 
{
    // 接收 CAN 帧（非阻塞）
    ssize_t bytes_read = read(sock, frame, sizeof(struct can_frame));
    if (bytes_read < 0) 
    {
        // 非阻塞读取，无数据返回 <0 时忽略
        return 0;
    }

    if (bytes_read > 0)
    {
        printf("Received CAN message: ID=0x%X,Len=%d,Data=", frame->can_id, frame->can_dlc);
        for (int i = 0; i < frame->can_dlc; i++) 
        {
            printf("%02X ", frame->data[i]);
        }
        printf("\n");
        return 1;
    }

    return 0;
}



void close_can_socket(int sock) 
{

    // 关闭 CAN 套接字
    if (close(sock) < 0) 
    {
        perror("Close failed");
        exit(EXIT_FAILURE);
    }
    printf("CAN socket closed\n");
}



