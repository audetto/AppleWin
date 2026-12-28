#ifndef QVIDEO_H
#define QVIDEO_H

#include <QOpenGLWidget>

#define QVIDEO_BASECLASS QOpenGLWidget
// #define QVIDEO_BASECLASS QWidget

class QVideo : public QVIDEO_BASECLASS
{
    Q_OBJECT
public:
    explicit QVideo(QWidget *parent = nullptr);

    QImage getScreen() const;
    void loadVideoSettings();
    void unloadVideoSettings();
    void displayLogo();

signals:

public slots:

protected:
    bool event(QEvent *event) override;

    void paintEvent(QPaintEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;

private:
    QImage myLogo;

    int mySX = 0;
    int mySY = 0;
    int mySW = 0;
    int mySH = 0;
    int myWidth = 0;
    int myHeight = 0;

    int myLogoX = 0;
    int myLogoY = 0;

    quint8 *myFrameBuffer = nullptr;

    QImage getScreenImage() const;
};

#endif // QVIDEO_H
