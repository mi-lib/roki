#include <roki/rk_cd.h>

static bool ph_vertices_equal(zPH3D *a, zPH3D *b)
{
  int i;

  if( zPH3DVertNum(a) != zPH3DVertNum(b) ) return false;
  for( i=0; i<zPH3DVertNum(a); i++ )
    if( !zVec3DEqual( zPH3DVert(a,i), zPH3DVert(b,i) ) ) return false;
  return true;
}

static void assert_chain_reg_fixed(void)
{
  rkChain chain;
  rkCD cd;

  rkChainReadZTK( &chain, "cd_fixed.ztk" );
  rkCDCreate( &cd );
  zAssert( rkCDRegisterChain (zero DOF), rkCDRegisterChain( &cd, &chain, RK_CD_CELL_STAT ) == &cd );
  zAssert( rkCDRegisterChain (fixed cell), zListSize(&cd.clist) == 1 );
  rkCDDestroy( &cd );
  rkChainDestroy( &chain );
}

static void assert_chain_reg_pose(rkCDCellType type)
{
  rkChain chain, fixed;
  rkCD cd;
  rkCDCell *cell;
  rkCDPair *pair;
  zVec dis, restored;
  zFrame3D frames[3];
  zPH3D expected;
  zBox3D obb;
  zAABox3D aabb;
  int i, size, external_count;
  bool frames_equal, pairs_valid, geometry_equal;

  rkChainReadZTK( &chain, "cd_chain.ztk" );
  size = rkChainJointSize( &chain );
  dis = zVecAlloc( size );
  restored = zVecAlloc( size );
  /* Swap which link pair overlaps, and rotate the root. */
  zVecElemNC(dis,0) = 1;
  zVecElemNC(dis,2) = 2;
  zVecElemNC(dis,5) = 0.4;
  zVecElemNC(dis,6) = -0.3;
  zVecElemNC(dis,12) = 0.5;
  rkChainFK( &chain, dis );
  for( i=0; i<3; i++ ) frames[i] = *rkChainLinkWldFrame(&chain,i);
  rkCDCreate( &cd );
  zAssert( rkCDRegisterChain (posed chain), rkCDRegisterChain( &cd, &chain, type ) == &cd );
  rkChainGetJointDisAll( &chain, restored );
  zAssert( rkCDRegisterChain (joint displacement), zVecEqual( dis, restored, zTOL ) );
  frames_equal = true;
  for( i=0; i<3; i++ )
    if( !zFrame3DEqual( &frames[i], rkChainLinkWldFrame(&chain,i) ) ) frames_equal = false;
  zAssert( rkCDRegisterChain (world frames), frames_equal );
  pairs_valid = zListSize(&cd.plist) == ( type == RK_CD_CELL_STAT ? 0 : 2 );
  zListForEach( &cd.plist, pair )
    if( pair->data.cell[0]->data.link != rkChainLink(&chain,1) &&
        pair->data.cell[1]->data.link != rkChainLink(&chain,1) ) pairs_valid = false;
  zAssert( rkCDRegisterChain (neutral self-collision pairs), pairs_valid );
  geometry_equal = true;
  zListForEach( &cd.clist, cell ){
    zPH3DClone( zShape3DPH(cell->data.shape), &expected );
    zPH3DXform( zShape3DPH(cell->data.shape), &frames[cell->data.link-rkChainLink(&chain,0)], &expected );
    zBox3DXform( &cell->data.bb, &frames[cell->data.link-rkChainLink(&chain,0)], &obb );
    zBox3DToAABox3D( &obb, &aabb );
    if( !ph_vertices_equal( &expected, &cell->data.ph ) ||
        !zVec3DEqual( &aabb.min, &cell->data.aabb.min ) ||
        !zVec3DEqual( &aabb.max, &cell->data.aabb.max ) ) geometry_equal = false;
    zPH3DDestroy( &expected );
  }
  zAssert( rkCDRegisterChain (world geometry), geometry_equal );
  rkChainReadZTK( &fixed, "cd_fixed.ztk" );
  rkCDRegisterChain( &cd, &fixed, RK_CD_CELL_MOVE );
  external_count = 0;
  zListForEach( &cd.plist, pair )
    if( pair->data.cell[0]->data.chain != pair->data.cell[1]->data.chain ) external_count++;
  zAssert( rkCDRegisterChain (inter-chain pairs), external_count == 3 );
  rkCDDestroy( &cd );
  rkChainDestroy( &fixed );
  rkChainDestroy( &chain );
  zVecFreeAtOnce( 2, dis, restored );
}

static void assert_colchk_boxes(double height, bool expected)
{
  rkChain a, b;
  rkCD cd;

  rkChainReadZTK( &a, "cd_fixed.ztk" );
  rkChainReadZTK( &b, "cd_fixed.ztk" );
  zVec3DCreate( rkLinkOrgPos(rkChainLink(&b,0)), 0, 0, height );
  rkChainUpdateFK( &b );
  rkCDCreate( &cd );
  rkCDRegisterChain( &cd, &a, RK_CD_CELL_STAT );
  rkCDRegisterChain( &cd, &b, RK_CD_CELL_MOVE );
  zAssert( rkCDRegisterChain (box pair), zListSize(&cd.plist) == 1 );
  zAssert( rkCDColChkAABB, rkCDColChkAABB( &cd, 0 ) == expected );
  zAssert( rkCDColChkOBB, rkCDColChkOBB( &cd, 0 ) == expected );
  zAssert( rkCDColChkGJK, rkCDColChkGJK( &cd, 0 ) == expected );
  rkCDDestroy( &cd );
  rkChainDestroy( &a );
  rkChainDestroy( &b );
}

static void assert_colchk_motion(void)
{
  rkChain a, b;
  rkCD cd;

  rkChainReadZTK( &a, "cd_fixed.ztk" );
  rkChainReadZTK( &b, "cd_fixed.ztk" );
  zVec3DCreate( rkLinkOrgPos(rkChainLink(&b,0)), 0, 0, 0.2 );
  rkChainUpdateFK( &b );
  rkCDCreate( &cd );
  rkCDRegisterChain( &cd, &a, RK_CD_CELL_STAT );
  rkCDRegisterChain( &cd, &b, RK_CD_CELL_MOVE );
  zAssert( rkCDColChkGJK (separated), !rkCDColChkGJK( &cd, 0 ) );
  zVec3DCreate( rkLinkOrgPos(rkChainLink(&b,0)), 0, 0, 0.05 );
  rkChainUpdateFK( &b );
  zAssert( rkCDColChkGJK (overlapping after motion), rkCDColChkGJK( &cd, 0 ) );
  zVec3DCreate( rkLinkOrgPos(rkChainLink(&b,0)), 0, 0, 0.2 );
  rkChainUpdateFK( &b );
  zAssert( rkCDColChkGJK (separated after motion), !rkCDColChkGJK( &cd, 0 ) );
  rkCDDestroy( &cd );
  rkChainDestroy( &a );
  rkChainDestroy( &b );
}

/* check if rkCDColChkGJK and rkCDColChkGJKOnly give the same result for boxes facing each other with a
 * gap slightly different from a margin, which are located within a distance from the origin.
 * The gaps equal and too close to the margin are tested only for the zero margin, since the results for
 * them depend on rounding errors otherwise.
 * rkCDColChkAABB and rkCDColChkOBB may accept touching boxes due to rounding errors, so that they are not
 * tested for them. The result of rkCDColChkAABB for boxes apart from each other is tested only if the
 * boxes are aligned to the axes. */
static void assert_colchk_gap(double distance, double margin)
{
  const double gap[] = { -1.0e-9, 1.0e-9, 0, 5.0e-13 };
  const int gap_num = margin == 0 ? 4 : 2;
  const int n = 100;
  rkChain a, b;
  rkCD cd;
  zVec3D pos, offset, aa;
  zMat3D att;
  int i, j;
  bool expected, result_aabb = true, result_obb = true, result_gjk = true, result_gjk_only = true;

  rkChainReadZTK( &a, "cd_fixed.ztk" );
  rkChainReadZTK( &b, "cd_fixed.ztk" );
  rkCDCreate( &cd );
  rkCDRegisterChain( &cd, &a, RK_CD_CELL_MOVE );
  rkCDRegisterChain( &cd, &b, RK_CD_CELL_MOVE );
  for( i=0; i<n; i++ ){
    zVec3DCreate( &pos, zRandF(-distance,distance), zRandF(-distance,distance), zRandF(-distance,distance) );
    if( i % 2 == 0 ){
      zMat3DIdent( &att );
    } else{
      zVec3DCreate( &aa, zRandF(-zPI,zPI), zRandF(-zPI,zPI), zRandF(-zPI,zPI) );
      zMat3DFromAA( &att, &aa );
    }
    zFrame3DCreate( rkLinkOrgFrame(rkChainLink(&a,0)), &pos, &att );
    rkChainUpdateFK( &a );
    for( j=0; j<gap_num; j++ ){
      zVec3DCreate( &offset, zRandF(-0.05,0.05), zRandF(-0.05,0.05), 0.1 + margin + gap[j] );
      zXform3D( rkLinkOrgFrame(rkChainLink(&a,0)), &offset, rkLinkOrgPos(rkChainLink(&b,0)) );
      zMat3DCopy( &att, rkLinkOrgAtt(rkChainLink(&b,0)) );
      rkChainUpdateFK( &b );
      expected = gap[j] < 0;
      if( gap[j] != 0 ){
        if( ( i % 2 == 0 || expected ) && rkCDColChkAABB( &cd, margin ) != expected ) result_aabb = false;
        if( rkCDColChkOBB( &cd, margin ) != expected ) result_obb = false;
      }
      if( rkCDColChkGJK( &cd, margin ) != expected ) result_gjk = false;
      rkCDColChkGJKOnly( &cd, margin );
      if( zListHead(&cd.plist)->data.is_col != expected ) result_gjk_only = false;
    }
  }
  rkCDDestroy( &cd );
  rkChainDestroy( &a );
  rkChainDestroy( &b );
  eprintf( "distance: %g, margin: %g\n", distance, margin );
  zAssert( rkCDColChkAABB (gap close to the margin), result_aabb );
  zAssert( rkCDColChkOBB (gap close to the margin), result_obb );
  zAssert( rkCDColChkGJK (gap close to the margin), result_gjk );
  zAssert( rkCDColChkGJKOnly (gap close to the margin), result_gjk_only );
}

int main(void)
{
  zRandInit();
  assert_chain_reg_fixed();
  assert_colchk_motion();
  assert_colchk_boxes( 0.2, false );
  assert_colchk_boxes( 0.1, false ); /* touching boxes are not in collision */
  assert_colchk_boxes( 0.05, true );
  assert_colchk_gap( 0, 0 );
  assert_colchk_gap( 0, 0.01 );
  assert_colchk_gap( 0, -0.01 );
  assert_colchk_gap( 1, 0 );
  assert_colchk_gap( 1, 0.01 );
  assert_colchk_gap( 1, -0.01 );
  assert_colchk_gap( 100, 0 );
  assert_colchk_gap( 100, 0.01 );
  assert_colchk_gap( 100, -0.01 );
  assert_chain_reg_pose( RK_CD_CELL_MOVE );
  assert_chain_reg_pose( RK_CD_CELL_STAT );
  return EXIT_SUCCESS;
}
