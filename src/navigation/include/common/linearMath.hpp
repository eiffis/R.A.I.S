#pragma once


class linear
{
    public:
        linear(float x, float y, float z): _x(x), _y(y), _z(z)
        {}
        ~linear() = default;
        const float &getX() const {
            return _x;
        }
        const float &getY() const {
            return _y;
        }
        const float &getZ() const  {
            return _z;
        }
    private:
        float _x;
        float _y;
        float _z;
};

class angular
{
    public:
        angular(float x, float y, float z): _x(x), _y(y), _z(z)
        {}
        ~angular() = default;
        const float &getX() const {
            return _x;
        }
        const float &getY() const {
            return _y;
        }
        const float &getZ() const  {
            return _z;
        }
    private:
        float _x;
        float _y;
        float _z;
};
