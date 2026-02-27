#include <GL/glut.h>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <array>
#include "IMUSensor.h"

// ---------- Quaternion utilities ----------
struct Quat {
  double w{1}, x{0}, y{0}, z{0};
};

static Quat normalize(const Quat& q) {
  double n = std::sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
  if (n <= 0) return {1,0,0,0};
  return {q.w/n, q.x/n, q.y/n, q.z/n};
}

static std::array<float, 16> quatToMat4(const Quat& q_in) {
  Quat q = normalize(q_in);
  const double w = q.w, x = q.x, y = q.y, z = q.z;
  const double xx = x*x, yy = y*y, zz = z*z;
  const double xy = x*y, xz = x*z, yz = y*z;
  const double wx = w*x, wy = w*y, wz = w*z;

  double r00 = 1.0 - 2.0*(yy + zz), r01 = 2.0*(xy - wz), r02 = 2.0*(xz + wy);
  double r10 = 2.0*(xy + wz), r11 = 1.0 - 2.0*(xx + zz), r12 = 2.0*(yz - wx);
  double r20 = 2.0*(xz - wy), r21 = 2.0*(yz + wx), r22 = 1.0 - 2.0*(xx + yy);

  std::array<float,16> m{};
  m[0] = r00; m[4] = r01; m[8] = r02; m[12] = 0.0f;
  m[1] = r10; m[5] = r11; m[9] = r12; m[13] = 0.0f;
  m[2] = r20; m[6] = r21; m[10]= r22; m[14] = 0.0f;
  m[3] = 0.0f; m[7] = 0.0f; m[11]= 0.0f; m[15] = 1.0f;
  return m;
}

// ---------- Globals & Visualization ----------
static Quat g_q; 
static int g_width = 900, g_height = 600;
IMUSensor imu; 
static int print_counter = 0;

static void drawAxes(float len=1.2f) {
  glLineWidth(2.0f);
  glBegin(GL_LINES);
  glColor3f(1,0,0); glVertex3f(0,0,0); glVertex3f(len,0,0);
  glColor3f(0,1,0); glVertex3f(0,0,0); glVertex3f(0,len,0);
  glColor3f(0,0,1); glVertex3f(0,0,0); glVertex3f(0,0,len);
  glEnd();
}

static void display() {
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();
  gluLookAt(0, 0, 3.0, 0, 0, 0, 0, 1, 0);

  drawAxes();

  auto M = quatToMat4(g_q);
  glPushMatrix();
  glMultMatrixf(M.data());

  drawAxes(0.9f);

  glEnable(GL_POLYGON_OFFSET_FILL);
  glPolygonOffset(1.0f, 1.0f);
  glColor3f(0.7f, 0.7f, 0.9f);
  glutSolidCube(1.0f);
  glDisable(GL_POLYGON_OFFSET_FILL);

  glColor3f(1,1,1);
  glutWireCube(1.01f);
  glPopMatrix();

  glutSwapBuffers();
}

static void reshape(int w, int h) {
  g_width = w; g_height = h;
  glViewport(0, 0, w, h);
  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();
  gluPerspective(60.0, (h>0)? (double)w/(double)h : 1.0, 0.1, 100.0);
  glMatrixMode(GL_MODELVIEW);
}

static void idle() {
    float ax, ay, az, gx, gy, gz, mx, my, mz;
    
    // Read all 9 axes
    imu.readRawData(ax, ay, az, gx, gy, gz, mx, my, mz);
    
    // Process 6-DOF math for the cube visualization
    imu.updateMadgwick(gx, gy, gz, ax, ay, az);
    imu.getQuaternion(g_q.w, g_q.x, g_q.y, g_q.z);
    
    // Print to terminal neatly every 20 frames
    print_counter++;
    if (print_counter >= 20) {
        printf("A(g): %5.2f %5.2f %5.2f | G(r/s): %5.2f %5.2f %5.2f | M(G): %5.2f %5.2f %5.2f \r", 
               ax, ay, az, gx, gy, gz, mx, my, mz);
        fflush(stdout); 
        print_counter = 0;
    }
    
    glutPostRedisplay(); 
}

static void keyboard(unsigned char key, int, int) {
  if (key == 27 || key == 'q') std::exit(0);
}

int main(int argc, char** argv) {
  imu.initialize();

  glutInit(&argc, argv);
  glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
  glutInitWindowSize(g_width, g_height);
  glutCreateWindow("9-DOF IMU Data & Real-Time Quaternion Cube");

  glEnable(GL_DEPTH_TEST);
  glClearColor(0.08f, 0.08f, 0.10f, 1.0f);
  
  glutDisplayFunc(display);
  glutReshapeFunc(reshape);
  glutKeyboardFunc(keyboard);
  glutIdleFunc(idle); 

  glutMainLoop();
  return 0;
}
