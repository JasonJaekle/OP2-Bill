#include "Server.h"
#include "utils.h"
#include <ifaddrs.h>
#include <fcntl.h>
#include <netdb.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <net/if.h>
#include <sys/socket.h>
#include <cstdlib>



CServer::CServer(void)
    :   m_socketClient(-1)
    ,   m_socketRendevouz(-1)
    ,   m_vecbWritePending()
{ }



void CServer::CloseSocket(SOCKET *psocket)
{
    if (*psocket == c_socketInvalid)
        return;

    //Close down the socket nicely, if possible
    (void)shutdown(*psocket, SD_SEND);
#if defined(_WIN32)
    ::closesocket(*psocket);
#else
    close(*psocket);
#endif//defined(_WIN32)

    *psocket = c_socketInvalid;
}



errno_t CServer::CreateSocket(int aifamily, int aisockettype, int aiprotocol, SOCKET *psocketRet)
{
    errno_t errnoRet = 0;


    *psocketRet = socket(
        aifamily,
        aisockettype,
        aiprotocol);
    if (*psocketRet == c_socketInvalid)
        errnoRet = errno;
    else
        {
        int rgbitfIO;


        if ((rgbitfIO = fcntl(*psocketRet, F_GETFL, 0)) == -1)
            rgbitfIO = 0;
        if (fcntl(*psocketRet, F_SETFL, rgbitfIO | O_NONBLOCK) < 0)
            {
            errnoRet = errno;
            CloseSocket(psocketRet);
            }
        }

    return (errnoRet);
}



errno_t CServer::Start(const char *szPort)
{
    errno_t errnoRet = 0;
    int iport = atoi(szPort);


    //printf("Starting server at port %d\n", iport);
    if (iport == 0)
        {
        errnoRet = EINVAL;
        goto LError;
        }

    //Create our rendevous socket
    //printf("Creating rendevous socket\n");
    if (m_socketRendevouz == -1)
        {
        //if ((errnoRet = CreateSocket(AF_INET6, SOCK_STREAM, IPPROTO_TCP, &m_socketRendevouz)) != 0)
        if ((errnoRet = CreateSocket(AF_INET, SOCK_STREAM, IPPROTO_TCP, &m_socketRendevouz)) != 0)
            goto LError;
        }

    //Bind the rendevous socket to an address
    //printf("Binding rendevous socket %d to port %d\n", m_socketRendevouz, iport);
    {
#ifdef NOTDEF
    struct sockaddr_in6 saUs = {0};


    saUs.sin6_family = AF_INET6;
    saUs.sin6_port = htons(iport);
    saUs.sin6_addr = in6addr_any;
#endif//NOTDEF
    struct sockaddr_in saUs = {0};
    saUs.sin_family = AF_INET;
    saUs.sin_port = htons(iport);
    saUs.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(m_socketRendevouz, (struct sockaddr*)&saUs, sizeof(saUs)) < 0)
        {
        errnoRet = errno;
        goto LError;
        }
    }
 
    //Set the "LINGER" timeout to zero so the rendevous socket closes
    //immediately at program termination.
    //printf("Turning off rendevous socket linger\n");
    {
    struct linger lingerRendevous = { 1, 0 }; // Linger active, timeout 0


    setsockopt(m_socketRendevouz, SOL_SOCKET, SO_LINGER, &lingerRendevous, sizeof(lingerRendevous));
    }
 
    // Now, listen for a connection
    //printf("Listening to rendevous socket\n");
    if (listen(m_socketRendevouz, 1))    // "1" is the maximal length of the queue
        errnoRet = errno;


    //printf("Server is listening\n");


LError:
    if (errnoRet != 0)
        {
        if (m_socketRendevouz != c_socketInvalid)
            CloseSocket(&m_socketRendevouz);
        }

    return (errnoRet);
}



void CServer::Stop(void)
{
    CloseSocket(&m_socketRendevouz);
    CloseSocket(&m_socketClient);
}



errno_t CServer::Update(UpdateResult *pupdateresultRet)
{
    errno_t errnoRet = 0;
    fd_set fdsetRead;
    fd_set fdsetWrite;
    int selectval;
    int cfd = 0;


    if (m_socketRendevouz < 0)
        {
        errnoRet = ENOTCONN;
        goto LError;
        }
    
    FD_ZERO(&fdsetRead);
    FD_ZERO(&fdsetWrite);

    FD_SET(m_socketRendevouz, &fdsetRead);
    cfd = m_socketRendevouz;

    if (m_socketClient >= 0)
        {
        FD_SET(m_socketClient, &fdsetRead);
        FD_SET(m_socketClient, &fdsetWrite);
        if (m_socketClient > cfd)
            cfd = m_socketClient;
        }

    //Any sockets ready?
    {
    timeval tv = {0};


    selectval = select(cfd + 1, &fdsetRead, &fdsetWrite, NULL, const_cast<timeval *>(&tv));
    }

    if (selectval < 0)
        {
        errnoRet = errno;
        goto LError;
        }

    if (m_socketClient >= 0)
        {
        //Ready to write to client?
        if (FD_ISSET(m_socketClient, &fdsetWrite))
            {
            while (!m_vecbWritePending.empty())
                {
                size_t cbWritten = write(m_socketClient, m_vecbWritePending.data(), m_vecbWritePending.size());


                if (cbWritten > 0)
                    {
                    std::vector<uint8_t>::iterator itBegin = m_vecbWritePending.begin();


                    m_vecbWritePending.erase(itBegin, itBegin + cbWritten);
                    }
                }
            }

        //Data ready to read from client?
        if (FD_ISSET(m_socketClient, &fdsetRead))
            {
            ssize_t cb;
            uint8_t rgb[4096];


            //printf("Reading from client\n");
            cb = read(m_socketClient, rgb, _countof(rgb));
            if (cb < 1)
                {
                bool fDisconnectClient = false;


                if (cb < 0)
                    {
                    errnoRet = errno;
                    if (errnoRet == EWOULDBLOCK)
                        errnoRet = 0;
                    else if (errnoRet == ECONNRESET)
                        {
                        errnoRet = 0;
                        fDisconnectClient = true;
                        }
                    else
                        {
                        printf("Client socket error: %s (%d)\n", strerror(errnoRet), errnoRet);
                        fDisconnectClient = true;
                        }
                    }
                else
                    {
                    //printf("Client disconnected.\n");
                    fDisconnectClient = true;
                    }

                if (fDisconnectClient)
                    {
                    CloseSocket(&m_socketClient);
                    m_socketClient = c_socketInvalid;
                    m_vecbWritePending.clear();

                    pupdateresultRet->result = UpdateResult::R_ClientDisconnected;
                    }
                }
            else
                {
                //printf("Read %d bytes from client\n", cb);
                pupdateresultRet->result = UpdateResult::R_ClientRead;
                pupdateresultRet->vecb.assign(rgb, rgb + cb);
                }
            }
        }

    if ((pupdateresultRet->result == UpdateResult::R_None) && FD_ISSET(m_socketRendevouz, &fdsetRead))
        {
        //printf("Accepting new client\n");

        if (m_socketClient < 0)
            {
            sockaddr_storage sastorage;
            socklen_t cb;


            cb = sizeof(sastorage);
            m_socketClient = accept(m_socketRendevouz, reinterpret_cast<sockaddr *>(&sastorage), &cb);
            if (m_socketClient < 0)
                {
                errnoRet = errno;
                //printf("accept() returned error: %s (%d)", strerror(errnoRet), errnoRet);
                }
            else
                {
                char szHost[256] = "unknown";


                if (getnameinfo(reinterpret_cast<sockaddr *>(&sastorage), cb, szHost, _countof(szHost), NULL, 0, 0) != 0)
                    {
                    
                    }
                //printf("Client %s connected.\n", szHost);

                m_vecbWritePending.clear();
                pupdateresultRet->result = UpdateResult::R_ClientConnected;
                pupdateresultRet->strClient = szHost;
                }
            }
        }


LError:
    return (errnoRet);
}
   


errno_t CServer::Write(const void *pv, size_t cb)
{
    errno_t errnoRet = 0;
    int cbWritten;


    if (m_socketClient < 0)
        {
        errnoRet = ENOTCONN;
        goto LError;
        }

    cbWritten = write(m_socketClient, pv, cb);
    if (cbWritten < 0)
        {
        if (errno != EWOULDBLOCK)
            errnoRet = errno;
        }
    if (errnoRet == 0)
        {
        cb -= cbWritten;
        if (cb > 0)
            {
            const uint8_t *pb = reinterpret_cast<const uint8_t *>(pv) + cbWritten;


            m_vecbWritePending.insert(m_vecbWritePending.end(), pb, pb + cb);
            }
        }

LError:
    return (errnoRet);
}
