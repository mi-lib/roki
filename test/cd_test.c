#include <roki/rk_cd.h>

#define N 100

#define TOL (1.0e-10)

/* set the frames of two chains, which are moved together by a frame, where the frame of the second
 * one is that of the first one offset by (x,y,z). */
static void set_pair(rkChain *chain0, rkChain *chain1, zFrame3D *frame, double x, double y, double z)
{
  zVec3D offset;
  zVec6D dis;

  zVec3DCopy( zFrame3DPos(frame), zVec6DLin(&dis) );
  zMat3DToAA( zFrame3DAtt(frame), zVec6DAng(&dis) );
  rkChainLinkJointSetDis( chain0, 0, dis.e );
  rkChainUpdateFK( chain0 );
  zVec3DCreate( &offset, x, y, z );
  zXform3D( frame, &offset, zVec6DLin(&dis) );
  rkChainLinkJointSetDis( chain1, 0, dis.e );
  rkChainUpdateFK( chain1 );
}

static void random_frame(zFrame3D *frame)
{
  zVec3DCreate( zFrame3DPos(frame), zRandF(-1,1), zRandF(-1,1), zRandF(-1,1) );
  zMat3DFromZYX( zFrame3DAtt(frame), zRandF(-zPI,zPI), zRandF(-zPI_2,zPI_2), zRandF(-zPI,zPI) );
}

/* check if contact axes are orthonormal and the first one is the normal vector. */
static bool check_axis(zVec3D axis[], zVec3D *norm)
{
  return zVec3DEqual( &axis[0], norm ) &&
         zIsTiny( zVec3DNorm( &axis[1] ) - 1 ) &&
         zIsTiny( zVec3DNorm( &axis[2] ) - 1 ) &&
         zIsTiny( zVec3DInnerProd( &axis[0], &axis[1] ) ) &&
         zIsTiny( zVec3DInnerProd( &axis[1], &axis[2] ) ) &&
         zIsTiny( zVec3DInnerProd( &axis[2], &axis[0] ) );
}

static rkCDPair *head_pair(rkCD *cd){ return zListHead( &cd->plist ); }

static bool pair_is_apart(rkCD *cd)
{
  return !head_pair(cd)->data.is_col && cd->colnum == 0;
}

/* vertex-based collision check of two unit cubes [0,1]^3 in the local frames, where the second one
 * is offset by (0.5,0.6,0.7). A vertex (1,1,1) of the first cube penetrates the second one, whose
 * closest boundary is z=0.7 in the frame of the first one, and a vertex (0.5,0.6,0.7) of the second
 * cube penetrates the first one, whose closest boundary is z=1. */
#define VERT_OFFSET_X 0.5
#define VERT_OFFSET_Y 0.6
#define VERT_OFFSET_Z 0.7

/* check a vertex in the list against the expected one in the frame of the first cube. */
static bool check_vert(rkCDVert *v, zFrame3D *frame, double vx, double vy, double vz, double pz, double nz)
{
  zVec3D p, vert_expected, pro_expected, norm_expected;

  zXform3D( frame, zVec3DCreate( &p, vx, vy, vz ), &vert_expected );
  zXform3D( frame, zVec3DCreate( &p, vx, vy, pz ), &pro_expected );
  zMulMat3DVec3D( zFrame3DAtt(frame), zVec3DCreate( &p, 0, 0, nz ), &norm_expected );
  return zVec3DEqual( v->data.vert, &vert_expected ) &&
         zVec3DEqual( &v->data.pro, &pro_expected ) &&
         zVec3DEqual( &v->data.ref, &pro_expected ) &&
         zVec3DEqual( &v->data.norm, &norm_expected );
}

/* check the list of vertices of the pair of the cubes, where the second one is offset by z along z-axis. */
static bool check_vlist(rkCD *cd, rkChain *cube0, zFrame3D *frame, double z, bool *axis_ok)
{
  rkCDPair *cp;
  rkCDVert *v;
  bool found[2] = { false, false };

  cp = head_pair( cd );
  if( !cp->data.is_col || cd->colnum != 2 || zListSize(&cp->data.vlist) != 2 ) return false;
  zListForEach( &cp->data.vlist, v ){
    if( v->data.cell->data.chain == cube0 ){
      if( !check_vert( v, frame, 1, 1, 1, z, -1 ) ) return false;
      found[0] = true;
    } else{
      if( !check_vert( v, frame, VERT_OFFSET_X, VERT_OFFSET_Y, z, 1, 1 ) ) return false;
      found[1] = true;
    }
    if( !check_axis( v->data.axis, &v->data.norm ) ) *axis_ok = false;
  }
  return found[0] && found[1];
}

static void set_cubes_vert(rkChain *cube0, rkChain *cube1, zFrame3D *frame, double dx)
{
  set_pair( cube0, cube1, frame, VERT_OFFSET_X + dx, VERT_OFFSET_Y, VERT_OFFSET_Z );
}

void assert_colchk_vert(void)
{
  rkChain cube0, cube1;
  rkCD cd;
  zFrame3D frame;
  int i;
  bool result[4] = { true, true, true, true }, axis_ok = true;

  rkChainReadZTK( &cube0, "cd_cube.ztk" );
  rkChainReadZTK( &cube1, "cd_cube.ztk" );
  rkCDCreate( &cd );
  rkCDRegisterChain( &cd, &cube0, RK_CD_CELL_MOVE );
  rkCDRegisterChain( &cd, &cube1, RK_CD_CELL_MOVE );
  for( i=0; i<N; i++ ){
    /* vertices newly registered */
    random_frame( &frame );
    set_cubes_vert( &cube0, &cube1, &frame, 3 );
    rkCDColChkVert( &cd, 0 );
    set_cubes_vert( &cube0, &cube1, &frame, 0 );
    rkCDColChkVert( &cd, 0 );
    if( !check_vlist( &cd, &cube0, &frame, VERT_OFFSET_Z, &axis_ok ) ) result[0] = false;
    /* vertices inherited from the previous step, where the cubes are moved together */
    random_frame( &frame );
    set_cubes_vert( &cube0, &cube1, &frame, 0 );
    rkCDColChkVert( &cd, 0 );
    if( !check_vlist( &cd, &cube0, &frame, VERT_OFFSET_Z, &axis_ok ) ) result[1] = false;
    if( !axis_ok ) result[2] = false;
    /* cubes apart from each other */
    set_cubes_vert( &cube0, &cube1, &frame, 3 );
    rkCDColChkVert( &cd, 0 );
    if( !pair_is_apart( &cd ) || !zListIsEmpty( &head_pair(&cd)->data.vlist ) ) result[3] = false;
  }
  zAssert( rkCDColChkVert (vertices newly registered), result[0] );
  zAssert( rkCDColChkVert (vertices inherited from the previous step), result[1] );
  zAssert( rkCDColChkVert (contact axes of vertices), result[2] );
  zAssert( rkCDColChkVert (shapes apart from each other), result[3] );
  rkCDDestroy( &cd );
  rkChainDestroy( &cube0 );
  rkChainDestroy( &cube1 );
}

/* vertex-based collision check with a margin of the two unit cubes. If the second one is offset by
 * 1+gap along z-axis, the vertex (1,1,1) of the first cube and (0.5,0.6,1+gap) of the second one are
 * outside of the other cubes by gap, or penetrate them by -gap if gap is negative. */
void assert_colchk_vert_margin(void)
{
  rkChain cube0, cube1;
  rkCD cd;
  zFrame3D frame;
  const double gap = 0.01;
  int i;
  bool result[5] = { true, true, true, true, true }, axis_ok = true;

  rkChainReadZTK( &cube0, "cd_cube.ztk" );
  rkChainReadZTK( &cube1, "cd_cube.ztk" );
  rkCDCreate( &cd );
  rkCDRegisterChain( &cd, &cube0, RK_CD_CELL_MOVE );
  rkCDRegisterChain( &cd, &cube1, RK_CD_CELL_MOVE );
  for( i=0; i<N; i++ ){
    /* vertices outside of the other cubes by more than the margin */
    random_frame( &frame );
    set_pair( &cube0, &cube1, &frame, VERT_OFFSET_X, VERT_OFFSET_Y, 1 + gap );
    rkCDColChkVert( &cd, 0.9 * gap );
    if( !pair_is_apart( &cd ) || !zListIsEmpty( &head_pair(&cd)->data.vlist ) ) result[0] = false;
    /* vertices outside of the other cubes by less than the margin */
    rkCDColChkVert( &cd, 1.1 * gap );
    if( !check_vlist( &cd, &cube0, &frame, 1 + gap, &axis_ok ) ) result[1] = false;
    /* vertices newly registered inside of the other cubes with a positive margin */
    rkCDColChkVert( &cd, 0 );
    set_pair( &cube0, &cube1, &frame, VERT_OFFSET_X, VERT_OFFSET_Y, 1 - gap );
    rkCDColChkVert( &cd, 1.1 * gap );
    if( !check_vlist( &cd, &cube0, &frame, 1 - gap, &axis_ok ) ) result[2] = false;
    /* vertices that penetrate the other cubes by more than the allowance */
    rkCDColChkVert( &cd, -0.9 * gap );
    if( !check_vlist( &cd, &cube0, &frame, 1 - gap, &axis_ok ) ) result[3] = false;
    /* vertices that penetrate the other cubes by less than the allowance */
    rkCDColChkVert( &cd, -1.1 * gap );
    if( !pair_is_apart( &cd ) || !zListIsEmpty( &head_pair(&cd)->data.vlist ) ) result[4] = false;
  }
  zAssert( rkCDColChkVert (positive margin: vertices outside beyond the margin), result[0] );
  zAssert( rkCDColChkVert (positive margin: vertices outside within the margin), result[1] && axis_ok );
  zAssert( rkCDColChkVert (positive margin: vertices inside), result[2] && axis_ok );
  zAssert( rkCDColChkVert (negative margin: vertices beyond the allowance), result[3] && axis_ok );
  zAssert( rkCDColChkVert (negative margin: vertices within the allowance), result[4] );
  rkCDDestroy( &cd );
  rkChainDestroy( &cube0 );
  rkChainDestroy( &cube1 );
}

/* check the collision volume of the pair, whose volume, center and normal vector are expected in the
 * frame of the first chain. The normal vector is expected to be the z-axis of the world frame if nx,
 * ny and nz are all zero. */
static bool check_colvol(rkCD *cd, zFrame3D *frame, double vol, double cx, double cy, double cz, double nx, double ny, double nz)
{
  rkCDPair *cp;
  zVec3D p, center_expected, norm_expected;

  cp = head_pair( cd );
  if( !cp->data.is_col || cd->colnum != 1 ) return false;
  zXform3D( frame, zVec3DCreate( &p, cx, cy, cz ), &center_expected );
  zVec3DCreate( &p, nx, ny, nz );
  if( zVec3DIsTiny( &p ) )
    zVec3DCopy( ZVEC3DZ, &norm_expected );
  else{
    zVec3DNormalizeNCDRC( &p );
    zMulMat3DVec3D( zFrame3DAtt(frame), &p, &norm_expected );
  }
  return zIsTol( zPH3DVolume( &cp->data.colvol ) - vol, TOL ) &&
         zVec3DIsTol( zVec3DSubDRC( &center_expected, &cp->data.center ), TOL ) &&
         zVec3DIsTol( zVec3DSubDRC( &norm_expected, &cp->data.norm ), TOL ) &&
         check_axis( cp->data.axis, &cp->data.norm );
}

/* collision volume of a pair of chains whose first one is offset by (x,y,z), whose result is checked
 * against the expected values by check_colvol(), or checked to be apart if vol is not positive. */
static bool check_colvol_pair(const char *file0, const char *file1, int n, double x, double y, double z, double vol, double cx, double cy, double cz, double nx, double ny, double nz, bool check_gjk)
{
  rkChain chain0, chain1;
  rkCD cd;
  zFrame3D frame;
  int i;
  bool ret = true;

  rkChainReadZTK( &chain0, file0 );
  rkChainReadZTK( &chain1, file1 );
  rkCDCreate( &cd );
  rkCDRegisterChain( &cd, &chain0, RK_CD_CELL_MOVE );
  rkCDRegisterChain( &cd, &chain1, RK_CD_CELL_MOVE );
  for( i=0; i<n; i++ ){
    random_frame( &frame );
    set_pair( &chain0, &chain1, &frame, x, y, z );
    if( check_gjk && !rkCDColChkGJK( &cd, 0 ) ) ret = false; /* the convex hulls collide with each other */
    rkCDColVolCC3D( &cd );
    if( vol > 0 ){
      if( !check_colvol( &cd, &frame, vol, cx, cy, cz, nx, ny, nz ) ) ret = false;
    } else{
      if( !pair_is_apart( &cd ) ) ret = false;
    }
  }
  rkCDDestroy( &cd );
  rkChainDestroy( &chain0 );
  rkChainDestroy( &chain1 );
  return ret;
}

void assert_colvol_cc3d(void)
{
  /* the small cube [0.7,1.3]x[0.6,1.2]x[0.5,1.1] overlaps the unit cube in [0.7,1]x[0.6,1]x[0.5,1],
   * where its faces x=0.7, y=0.6 and z=0.5 inside the unit cube have area 0.2, 0.15 and 0.12. */
  zAssert( rkCDColVolCC3D (convex polyhedra),
    check_colvol_pair( "cd_cube.ztk", "cd_cube_small.ztk", N, 0.7, 0.6, 0.5, 0.06, 0.85, 0.8, 0.75, -0.2, -0.15, -0.12, false ) );
  /* the small cube [0.2,0.8]^3 inside the unit cube, which has no face inside of the unit cube */
  zAssert( rkCDColVolCC3D (polyhedron inside of another),
    check_colvol_pair( "cd_cube.ztk", "cd_cube_small.ztk", N, 0.2, 0.2, 0.2, 0.216, 0.5, 0.5, 0.5, 0, 0, 0, false ) );
  /* the small cube [1.7,2.3]x[0.7,1.3]x[0.7,1.3] overlaps the L-shape in [1.7,2]x[0.7,1]x[0.7,1] */
  zAssert( rkCDColVolCC3D (non-convex polyhedron),
    check_colvol_pair( "cd_lshape.ztk", "cd_cube_small.ztk", N, 1.7, 0.7, 0.7, 0.027, 1.85, 0.85, 0.85, -1, -1, -1, false ) );
  /* the small cube [1.2,1.8]x[1.2,1.8]x[0.2,0.8] in the notch of the L-shape, which is inside of the
   * convex hull of the L-shape */
  zAssert( rkCDColVolCC3D (non-convex polyhedron with a notch),
    check_colvol_pair( "cd_lshape.ztk", "cd_cube_small.ztk", N, 1.2, 1.2, 0.2, 0, 0, 0, 0, 0, 0, 0, true ) );
  /* a cube without the top face, which is not regarded to collide with any shape */
  zAssert( rkCDColVolCC3D (polyhedron not closed),
    check_colvol_pair( "cd_open.ztk", "cd_cube_small.ztk", N, 0.7, 0.6, 0.5, 0, 0, 0, 0, 0, 0, 0, false ) );
  /* cubes apart from each other */
  zAssert( rkCDColVolCC3D (shapes apart from each other),
    check_colvol_pair( "cd_cube.ztk", "cd_cube_small.ztk", N, 3, 0.6, 0.5, 0, 0, 0, 0, 0, 0, 0, false ) );
}

void assert_colvol_cc3d_vert(void)
{
  rkChain cube0, cube1;
  rkCD cd;
  rkContactInfo ci_rigid, ci_elastic;
  zFrame3D frame;
  int i;
  bool result[3] = { true, true, true }, axis_ok = true;

  rkContactInfoRigidCreate( &ci_rigid, 1000, 1, 0.5, 0.3, "cube", "cube" );
  rkContactInfoElasticCreate( &ci_elastic, 1000, 1, 0.5, 0.3, "cube", "cube" );
  rkChainReadZTK( &cube0, "cd_cube.ztk" );
  rkChainReadZTK( &cube1, "cd_cube.ztk" );
  rkCDCreate( &cd );
  rkCDRegisterChain( &cd, &cube0, RK_CD_CELL_MOVE );
  rkCDRegisterChain( &cd, &cube1, RK_CD_CELL_MOVE );
  for( i=0; i<N; i++ ){
    random_frame( &frame );
    /* a pair without contact information: vertices */
    head_pair(&cd)->data.ci = NULL;
    set_cubes_vert( &cube0, &cube1, &frame, 3 );
    rkCDColVolCC3DVert( &cd );
    set_cubes_vert( &cube0, &cube1, &frame, 0 );
    rkCDColVolCC3DVert( &cd );
    if( !check_vlist( &cd, &cube0, &frame, VERT_OFFSET_Z, &axis_ok ) ) result[0] = false;
    /* an elastic contact: vertices */
    head_pair(&cd)->data.ci = &ci_elastic;
    set_cubes_vert( &cube0, &cube1, &frame, 3 );
    rkCDColVolCC3DVert( &cd );
    set_cubes_vert( &cube0, &cube1, &frame, 0 );
    rkCDColVolCC3DVert( &cd );
    if( !check_vlist( &cd, &cube0, &frame, VERT_OFFSET_Z, &axis_ok ) ) result[1] = false;
    /* a rigid contact: collision volume [0.5,1]x[0.6,1]x[0.7,1] */
    head_pair(&cd)->data.ci = &ci_rigid;
    rkCDColVolCC3DVert( &cd );
    if( !check_colvol( &cd, &frame, 0.06, 0.75, 0.8, 0.85, -0.12, -0.15, -0.2 ) ) result[2] = false;
  }
  zAssert( rkCDColVolCC3DVert (pair without contact information), result[0] && axis_ok );
  zAssert( rkCDColVolCC3DVert (elastic contact), result[1] && axis_ok );
  zAssert( rkCDColVolCC3DVert (rigid contact), result[2] );
  rkCDDestroy( &cd );
  rkChainDestroy( &cube0 );
  rkChainDestroy( &cube1 );
  rkContactInfoDestroy( &ci_rigid );
  rkContactInfoDestroy( &ci_elastic );
}

int main(void)
{
  zRandInit();
  assert_colchk_vert();
  assert_colchk_vert_margin();
  assert_colvol_cc3d();
  assert_colvol_cc3d_vert();
  return 0;
}
