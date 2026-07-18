#ifndef GLSIMULATION_H
#define GLSIMULATION_H

#include <QOpenGLWidget>
#include <QOpenGLFunctions>

#include <QOpenGLFramebufferObject>

#include <QOpenGLShaderProgram>
#include <QOpenGLTexture>
#include <QOpenGLBuffer>
#include <QOpenGLVertexArrayObject>
#include <QKeyEvent>
#include <QMouseEvent>

#include <string>
#include <thread>
#include <chrono>
#include <atomic>
#include <mutex>
#include <unordered_map>
#include <filesystem>

#include "world.h"
#include "body.h"
#include "camera.h"
#include "ShadowMapTech.h"

#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/detail/file_parser_error.hpp>

class GlSimulation : public QOpenGLWidget, public QOpenGLFunctions
{
    Q_OBJECT
public:
    struct ScaleSettings
    {
        double time = 1.0;
        double orbitalDistance = 1.0e-4;
        double body = 1.0;
        double sun = 0.01;
        double smallObject = 1.0;
    };

    explicit GlSimulation(QWidget *parent);
    ~GlSimulation() override;
    const ScaleSettings &initialScaleSettings() const;
    void setTimeScale(double scale);
    void setDistanceScale(double scale);
    void setBodyScale(double scale);
    void setSunScale(double scale);
    void setSmallObjectScale(double scale);
    void resetCamera();

protected:
    void initializeGL() override;
    void resizeGL(int width, int height) override;
    void paintGL() override;
    void paintThreadfoo();
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;

private:
    bool createShaderProgramFromFiles(QOpenGLShaderProgram &shaderProgramm_, std::string vertesShader, std::string fragmentShader);
    bool createShaderProgramFromFiles(QOpenGLShaderProgram &shaderProgramm_, std::string vertesShader, std::string geometryShader, std::string fragmentShader);
    void readBodiesFromJson(std::string jsonName);
    void readSettings(std::string jsonName);
    double renderScaleFor(const Body &body) const;
    float shadowFarPlane() const;

    QOpenGLShaderProgram _shaderProgrammBody;

    std::unique_ptr<PointShadowMapTech> _shadowMapTechPtr;
    std::unique_ptr<ShadowMapTech> _localShadowMapTechPtr;
    bool _rendererReady = false;

    std::shared_ptr<World> _world;
    collision::ICollisionPipeline *_collisionPipeline = nullptr;
    std::vector<Body> _renderBodies;
    std::vector<BodyId> _renderBodyIds;
    std::filesystem::path _resourceRoot;
    Camera _cam;
    Eigen::Vector3d _initialCameraPosition = {0.0, 0.0, 160.0};
    Eigen::Quaterniond _initialCameraRotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d _initialCameraScale = Eigen::Vector3d::Ones();
    ScaleSettings _initialScales;
    Eigen::Vector3d _lastFollowPosition = Eigen::Vector3d::Zero();
    bool _hasFollowPosition = false;
    double _distanceScale = 1.0;
    double _bodyScale = 1.0;
    double _sunScale = 1.0;
    double _smallObjectScale = 1.0;
    double _cameraAcceleration = 30.0;
    double _cameraMaxSpeed = 80.0;
    double _cameraDamping = 6.0;
    double _cameraRotationSpeed = 45.0;
    std::atomic<bool> _resetCameraMotion = false;

    std::thread _paintThreadHandle;
    std::atomic<bool> _isPaintThreadRun = true;

    // Just bool because i don't see any bad consequnes.
    std::unordered_map<int, bool> _PressedKey;
    std::mutex _pressedKeyMutex;
};

#endif // GLSIMULATION_H
