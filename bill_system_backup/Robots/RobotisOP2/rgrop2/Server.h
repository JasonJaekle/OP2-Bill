#pragma once
#include "errnot.h"
#include <stdint.h>
#include <string>
#include <vector>



class CServer
{
public:
    struct UpdateResult
    {
        enum Result
        {
            R_None, //No result
            R_ClientConnected, //Client has connected
            R_ClientDisconnected, //Client has disconnected
            R_ClientRead, //Data read from client
        }; //enum Result

        Result result; //The result
        std::string strClient; //(ClientConnected) Name of client that connected
        std::vector<uint8_t> vecb; //(ClientRead) Data from client

        UpdateResult(void)
            :   result(R_None)
            ,   strClient()
            ,   vecb()
        { }
    }; //struct UpdateResult


public:
    CServer(void);

    errno_t Start(const char *szPort);
    void Stop(void);
    errno_t Update(UpdateResult *pupdateresultRet);
    errno_t Write(const void *pv, size_t cb);


protected:
    typedef int SOCKET;


protected:
    static const int SD_SEND = 1;
    static const SOCKET c_socketInvalid = -1;


protected:
    static errno_t CreateSocket(int aifamily, int aisockettype, int aiprotocol, SOCKET *psocketRet);
    static void CloseSocket(SOCKET *psocket);


protected:
    int m_socketClient;
    int m_socketRendevouz;
    std::vector<uint8_t> m_vecbWritePending; //Pending data to write to client
}; //class CServer
