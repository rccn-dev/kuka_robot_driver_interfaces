/* @author Aytaç Kahveci */
#ifndef KUKA_ClIENT_H
#define KUKA_ClIENT_H

#include <unistd.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <stdlib.h>
#include <netinet/in.h>
#include <netdb.h>
#include <iostream>
#include <chrono>
#include <stdio.h>
#include <string>
#include <string.h>
#include <type_traits>
#include <rclcpp/rclcpp.hpp>
#include <netinet/tcp.h>
namespace kuka_hw_interface
{
    class kukaClient
    {
    public:
        kukaClient() = default;

        explicit kukaClient(const std::string &host, int port)
        {
            connectToServer(host, port);
        }

        kukaClient(char *host, int port)
        {
            connectToServer(host ? std::string(host) : std::string(), port);
        }

        ~kukaClient()
        {
            disconnect();
        }

        void disconnect()
        {
            if (sockfd_ < 0)
            {
                connected_ = false;
                return;
            }

            shutdown(sockfd_, SHUT_RDWR);
            close(sockfd_);
            sockfd_ = -1;
            connected_ = false;
        }

        bool isConnected() const
        {
            return connected_;
        }

        template <class T>
        void readVariable(T *var)
        {
            if (!connected_)
            {
                warnOnce("KukaVarProxy server not available; read skipped.");
                return;
            }
            std::vector<unsigned char> buffer = var->getReadCommand();
            std::vector<unsigned char>::iterator next = buffer.begin();
            while (next != buffer.end())
            {
                int n = send(sockfd_, &(*next), std::distance(next, buffer.end()), 0);
                if (n == -1)
                {
                    RCLCPP_ERROR(logger_, "readVariable() failed to send data to server");
                    return;
                }
                next += n;
            }
            char head[7];
            int rec=0;
            while(rec < sizeof(head))
            {
                n = recv(sockfd_, &head, sizeof(head)-rec, 0);
                if(n < 0)
                {
                    RCLCPP_ERROR(logger_, "readVariable() failed to read header from server");
                    return;
                }
                rec += n;
            }
            char block[getInt(head,2)-3];
            rec=0;
            while(rec < sizeof(block))
            {
                n = recv(sockfd_, &block, sizeof(block)-rec, 0);
                if(n < 0)
                {
                    RCLCPP_ERROR(logger_, "readVariable() failed to read payload from server");
                    return;
                }
                rec += n;
            }
            std::vector<unsigned char> data;
            for(char c : head)
            {
                data.push_back(c);
            }
            for(char c : block)
            {
                data.push_back(c);
            }
            int id = getInt(head, 0);
            std::string strValue = "";
            for (int i=0; i<data.size(); i++)
            {
                strValue += data[7+i];
            }
            RCLCPP_DEBUG(logger_, "Received value: %s", strValue.c_str());
            RCLCPP_DEBUG(logger_, "Received id: %d", id);
            var->update(id, strValue, 1);
        }

        template <class T>
        void writeVariable(T *var)
        {
            if (!connected_)
            {
                warnOnce("KukaVarProxy server not available; write skipped.");
                return;
            }
            std::vector<unsigned char> buffer = var->getWriteCommand();
            std::vector<unsigned char>::iterator it = buffer.begin();
            while(it != buffer.end())
            {
                if((n = send(sockfd_, &(*it), std::distance(it,buffer.end()),0)) < 0)
                {
                    RCLCPP_ERROR(logger_, "writeVariable() failed to send data to server");
                    return;
                }
                it += n;
            }
            char head[7];
            int rec=0;
            while(rec < sizeof(head))
            {
                n = recv(sockfd_, &head, sizeof(head)-rec, 0);
                if(n < 0)
                {
                    RCLCPP_ERROR(logger_, "writeVariable() failed to read header from server");
                    return;
                }
                rec += n;
            }
            char block[getInt(head,2)-3];
            rec=0;
            while(rec < sizeof(block))
            {
                n = recv(sockfd_, &block, sizeof(block)-rec, 0);
                if(n < 0)
                {
                    RCLCPP_ERROR(logger_, "writeVariable() failed to read payload from server");
                    return;
                }
                rec += n;
            }
            std::vector<unsigned char> data;
            for(char c : head)
            {
                data.push_back(c);
            }
            for(char c : block)
            {
                data.push_back(c);
            }
            int id = getInt(head, 0);
            std::string strValue = "";
            for (int i=0; i<data.size(); i++)
            {
                strValue += data[7+i];
            }
            RCLCPP_DEBUG(logger_, "Received value in writeVariable function: %s", strValue.c_str());
            RCLCPP_DEBUG(logger_, "Received id in writeVariable function: %d", id);
        }

        int getInt(char* bytes, int off)
        {
            int a = (((bytes[off] << 8) & 0xFF00) | (bytes[off + 1] & 0xFF));
            return a;
        }
    private:
        void connectToServer(const std::string &host, int port)
        {
            logger_ = rclcpp::get_logger("kuka_ros_open_comm");
            if (host.empty())
            {
                warnOnce("Empty host provided; not attempting to connect.");
                connected_ = false;
                return;
            }

            sockfd_ = socket(AF_INET, SOCK_STREAM, 0);
            if (sockfd_ < 0)
            {
                RCLCPP_WARN(logger_, "Failed to create socket; KukaVarProxy unavailable");
                connected_ = false;
                return;
            }

            server = gethostbyname(host.c_str());
            if (server == nullptr)
            {
                RCLCPP_WARN(logger_, "Host lookup failed for %s; KukaVarProxy unavailable", host.c_str());
                close(sockfd_);
                sockfd_ = -1;
                connected_ = false;
                return;
            }

            memset((char*)&serverAddr_, 0, sizeof(serverAddr_));
            memcpy((char*)&serverAddr_.sin_addr.s_addr, (char*)server->h_addr, server->h_length);
            serverAddr_.sin_port = htons(port);
            serverAddr_.sin_family = AF_INET;

            if ((connect(sockfd_, (struct sockaddr*)&serverAddr_, sizeof(serverAddr_))) < 0)
            {
                RCLCPP_WARN(logger_, "Unable to connect to %s:%d; KukaVarProxy unavailable", host.c_str(), port);
                close(sockfd_);
                sockfd_ = -1;
                connected_ = false;
                return;
            }

            connected_ = true;
        }

        void warnOnce(const std::string &msg)
        {
            if (!warned_once_)
            {
                RCLCPP_WARN(logger_, "%s", msg.c_str());
                warned_once_ = true;
            }
        }

        int sockfd_{-1};
        int n{0};
        hostent *server{nullptr};
        sockaddr_in serverAddr_{};
        sockaddr_in clientAddr_{};
        bool connected_{false};
        bool warned_once_{false};
        rclcpp::Logger logger_{rclcpp::get_logger("kuka_ros_open_comm")};
    };
}
#endif
