#include <roki/rk_chain.h>

void chain_create_link(rkChain *chain, int i, rkJointCom *com)
{
  char name[BUFSIZ];

  sprintf( name, "link#%02d", i );
  rkLinkInit( rkChainLink(chain,i) );
  zNameSet( rkChainLink(chain,i), name );
  rkJointAssign( rkChainLinkJoint(chain,i), com );
}

void chain_add_link(rkChain *chain, int i, int p, rkJointCom *com)
{
  chain_create_link( chain, i, com );
  zVec3DCreate( rkChainLinkOrgPos(chain,i), 1, 0, 0 );
  zFrame3DCopy( rkChainLinkOrgFrame(chain,i), rkChainLinkAdjFrame(chain,i) );
  rkLinkAddChild( rkChainLink(chain,p), rkChainLink(chain,i) );
}

void chain_ik_init(rkChain *chain)
{
  int typenum;
  const int nj = 100;
  int i;

  for( typenum=0; rk_joint_com[typenum]; typenum++ );
  rkChainInit( chain );
  rkLinkArrayAlloc( rkChainLinkArray(chain), nj );
  for( i=0; i<nj; i++ ){
    chain_create_link( chain, i, rk_joint_com[zRandI(0,typenum-1)] );
    if( i > 0 )
      rkLinkAddChild( rkChainLink(chain,i-1), rkChainLink(chain,i) );
  }
  rkChainSetJointIDOffset( chain );
}

void assert_ik_find_constraint(void)
{
  const rkIKConstraint constraint_world_pos = {
    typestr: "world_pos",
  };
  const rkIKConstraint constraint1 = {
    typestr: "constraint1",
  };
  const rkIKConstraint constraint2 = {
    typestr: "constraint2",
  };

  zAssert( rkIKConstraintFind (predefined case), rkIKConstraintFind( "world_pos" ) );
  zAssert( rkIKConstraintListAdd, rkIKConstraintListAdd( &constraint1 ) );
  zAssert( rkIKConstraintListAdd, rkIKConstraintListAdd( &constraint2 ) );
  zAssert( rkIKConstraintListAdd (predefined case), !rkIKConstraintListAdd( &constraint_world_pos ) );
  zAssert( rkIKConstraintListAdd (duplicate case), rkIKConstraintListAdd( &constraint1 ) );
  zAssert( rkIKConstraintFind (user-defined case), rkIKConstraintFind( "constraint1" ) );
  zAssert( rkIKConstraintFind (undefined case), !rkIKConstraintFind( "constraint3" ) );
}

bool assert_ik_register_joint_one(void)
{
  rkChain chain;
  const int nj = 100;
  int i, j;
  double w;
  zIndex idx, ofs;
  int ofs_head;
  zVec wn;
  bool result = true;

  chain_ik_init( &chain );
  idx = zIndexCreate( rkChainLinkNum(&chain) );
  ofs = zIndexCreate( rkChainLinkNum(&chain) );
  wn  = zVecAlloc( rkChainJointSize(&chain) );
  zArraySize(idx) = 0;
  zVecSetSize( wn, 0 );

  ofs_head = 0;
  for( i=0; i<nj; i++ ){
    if( zRandI(0,1) == 0 && rkChainLinkJointDOF(&chain,i) > 0 ){
      rkChainRegisterIKJointID( &chain, i, ( w = zRandF(0,100) ) );
      zIndexIncSize( idx );
      zIndexSetElem( idx, zArraySize(idx)-1, i );
      zIndexSetElem( ofs, i, ofs_head );
      ofs_head += rkChainLinkJointDOF(&chain,i);
      for( j=0; j<rkChainLinkJointDOF(&chain,i); j++ )
        zVecSetElemNC( wn, zVecSize(wn)+j, w );
      zVecSizeNC(wn) += rkChainLinkJointDOF(&chain,i);
    } else
      zIndexSetElem( ofs, i, -1 );
  }

  if( !zIndexEqual( idx, chain._ik->_j_idx ) ){
    eprintf( "counted index:    " );
    zIndexFPrint( stderr, idx );
    eprintf( "registered index: " );
    zIndexFPrint( stderr, chain._ik->_j_idx );
    result = false;
  }
  if( !zIndexEqual( ofs, chain._ik->_j_ofs ) ){
    eprintf( "counted offset:    " );
    zIndexFPrint( stderr, ofs );
    eprintf( "registered offset: " );
    zIndexFPrint( stderr, chain._ik->_j_ofs );
    result = false;
  }
  if( !zVecEqual( wn, chain._ik->_j_wn, zTOL ) ){
    eprintf( "counted weighting vector:    " );
    zVecFPrint( stderr, wn );
    eprintf( "registered weighting vector: " );
    zVecFPrint( stderr, chain._ik->_j_wn );
    result = false;
  }
  rkChainDestroy( &chain );
  zIndexFree( idx );
  zIndexFree( ofs );
  zVecFree( wn );
  return result;
}

void assert_ik_register_joint(void)
{
  const int n = 100;
  int i;
  bool result = true;

  for( i=0; i<n; i++ )
    if( !assert_ik_register_joint_one() ) result = false;
  zAssert( rkChainRegisterIKJoint, result );
}

bool assert_ik_register_cell_one(void)
{
  rkChain chain;
  rkIKCell **cell, *cp;
  int cellcount;
  const int nc = 10;
  int i, priority_prev;
  bool result = true;
  rkIKCell *(*reg_ik_cell[])(rkChain*,const char*,int,rkIKAttr*,ubyte) = {
    rkChainRegisterIKCellWldPos,
    rkChainRegisterIKCellWldAtt,
    rkChainRegisterIKCellL2LPos,
    rkChainRegisterIKCellL2LAtt,
    rkChainRegisterIKCellCOM,
    rkChainRegisterIKCellAM,
    rkChainRegisterIKCellAMCOM,
    NULL,
  };
  char cell_name[BUFSIZ];
  const int max_priority = 10;

  cell = zAlloc( rkIKCell*, nc );
  chain_ik_init( &chain );
  for( cellcount=0; reg_ik_cell[cellcount]; cellcount++ );
  rkChainRegisterIKJointAll( &chain, 1 );
  for( i=0; i<nc; i++ ){
    sprintf( cell_name, "cell%d", i );
    cell[i] = reg_ik_cell[zRandI(0,cellcount-1)]( &chain, cell_name, zRandI(0,max_priority), NULL, RK_IK_ATTR_MASK_NONE );
  }
  priority_prev = max_priority + 1;
  zListForEach( &chain._ik->cell_list, cp ){
    if( rkIKCellPriority(cp) > priority_prev ){
      eprintf( "priority flipped (%d <-> %d).\n", priority_prev, rkIKCellPriority(cp) );
      result = false;
      break;
    }
  }

  cellcount = nc;
  for( i=0; i<nc; i++ ){
    if( zRandI(0,1) == 0 ){
      rkChainUnregisterAndDestroyIKCell( &chain, cell[i] );
      cellcount--;
    }
    if( cellcount == 1 ) break; /* a rare case */
  }
  cellcount *= 3;
  if( zMatRowSizeNC(chain._ik->_c_mat) != cellcount ){
    eprintf( "row size of constraint matrix = %d / %d\n", zMatRowSizeNC(chain._ik->_c_mat), cellcount );
    result = false;
  }
  if( zVecSizeNC(rkChainIKConstraintVec(&chain)) != cellcount ){
    eprintf( "size of constraint vector = %d / %d\n", zVecSizeNC(rkChainIKConstraintVec(&chain)), cellcount );
    result = false;
  }
  if( zVecSizeNC(chain._ik->_c_we) != cellcount ){
    eprintf( "size of weighting vector on residual = %d / %d\n", zVecSizeNC(chain._ik->_c_we), cellcount );
    result = false;
  }
  free( cell );
  rkChainDestroy( &chain );
  return result;
}

void assert_ik_register_cell(void)
{
  const int n = 100;
  int i;
  bool result = true;

  for( i=0; i<n; i++ ){
    if( !assert_ik_register_cell_one() ) result = false;
  }
  zAssert( rkChainRegisterIKCell + rkChainUnregisterAndDestroyIKCell, result );
}

void assert_ik_register_cell_dup(void)
{
  rkChain chain;
  const int n = 3;
  int i;
  bool result;

  chain_ik_init( &chain );
  for( i=0; i<n; i++ )
    rkChainRegisterIKCellWldPos( &chain, "ik_cell", 0, NULL, RK_IK_ATTR_MASK_ID );
  result = zListSize( &chain._ik->cell_list ) == 1;
  rkChainDestroy( &chain );
  zAssert( rkChainRegisterIKCellWldPos (duplicate case), result );
}

void assert_ik_find_cell(void)
{
  rkChain chain;
  rkIKCell *cell[3];
  char cell_name[BUFSIZ];
  const int n = 3;
  int i;
  bool result = true;

  chain_ik_init( &chain );
  for( i=0; i<n; i++ ){
    sprintf( cell_name, "cell%d", i );
    cell[i] = rkChainRegisterIKCellWldPos( &chain, cell_name, 0, NULL, RK_IK_ATTR_MASK_ID );
  }
  for( i=0; i<n; i++ ){
    sprintf( cell_name, "cell%d", i );
    if( rkChainFindIKCellByName( &chain, cell_name ) != cell[i] ) result = false;
  }
  rkChainDestroy( &chain );
  zAssert( rkChainFindIKCellByName, result );
}

bool check_priority(rkChain *chain, int p1, int p2, int p3, int p4, int p5)
{
  rkIKCell *cp;

  cp = zListTail(&chain->_ik->cell_list);
  if( rkIKCellPriority(cp) != p1 ) return false;
  cp = zListCellNext(cp);
  if( rkIKCellPriority(cp) != p2 ) return false;
  cp = zListCellNext(cp);
  if( rkIKCellPriority(cp) != p3 ) return false;
  cp = zListCellNext(cp);
  if( rkIKCellPriority(cp) != p4 ) return false;
  cp = zListCellNext(cp);
  if( rkIKCellPriority(cp) != p5 ) return false;
  return true;
}

void assert_ik_set_priority(void)
{
  rkChain chain;
  rkIKCell *cell[5];

  zRandInit();
  rkChainReadZTK( &chain, "../example/model/arm.ztk" );
  rkChainRegisterIKJointAll( &chain, 1.0e-7 );

  cell[0] = rkChainRegisterIKCellWldPos( &chain, NULL, 1, NULL, RK_IK_ATTR_MASK_NONE );
  cell[1] = rkChainRegisterIKCellWldPos( &chain, NULL, 2, NULL, RK_IK_ATTR_MASK_NONE );
  cell[2] = rkChainRegisterIKCellWldPos( &chain, NULL, 2, NULL, RK_IK_ATTR_MASK_NONE );
  cell[3] = rkChainRegisterIKCellWldPos( &chain, NULL, 4, NULL, RK_IK_ATTR_MASK_NONE );
  cell[4] = rkChainRegisterIKCellWldPos( &chain, NULL, 4, NULL, RK_IK_ATTR_MASK_NONE );

  rkChainSetIKCellPriority( &chain, cell[4], 0 );
  zAssert( rkChainSetIKCellPriority (ascent case), check_priority( &chain, 4, 2, 2, 1, 0 ) );

  rkChainSetIKCellPriority( &chain, cell[4], 10 );
  zAssert( rkChainSetIKCellPriority (descent case), check_priority( &chain, 10, 4, 2, 2, 1 ) );

  rkChainSetIKCellPriority( &chain, cell[4], 3 );
  zAssert( rkChainSetIKCellPriority (insert case), check_priority( &chain, 4, 3, 2, 2, 1 ) );

  rkChainDestroy( &chain );
}

void assert_ik_revol(void)
{
  const int nl = 5, n = 100;
  int i;
  rkChain chain;
  rkIKCell *cell;
  rkIKAttr attr;
  zVec dis;
  zVec3D err;
  bool result = true;

  rkChainInit( &chain );
  rkLinkArrayAlloc( rkChainLinkArray(&chain), nl );
  for( i=0; i<nl; i++ ){
    chain_create_link( &chain, i, i < nl-1 ? &rk_joint_revol : &rk_joint_fixed );
    if( i > 0 ){
      rkLinkAddChild( rkChainLink(&chain,i-1), rkChainLink(&chain,i) );
      zVec3DCreate( rkChainLinkOrgPos(&chain,i), 1, 0, 0 );
    }
    zFrame3DCopy( rkChainLinkOrgFrame(&chain,i), rkChainLinkAdjFrame(&chain,i) );
  }
  rkChainSetMass( &chain, 1.0 ); /* dummy weight */
  rkChainSetJointIDOffset( &chain );
  rkChainUpdateFK( &chain );
  rkChainUpdateID( &chain );

  dis = zVecAlloc( rkChainJointSize(&chain) );
  rkChainRegisterIKJointAll( &chain, 0.01 );

  attr.id = rkChainLinkNum(&chain)-1;
  zVec3DZero( &attr.attention_point );
  cell = rkChainRegisterIKCellWldPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  for( i=0; i<n; i++ ){
    zVec2DCreatePolar( (zVec2D*)&cell->data.ref.pos, zRandF(1,rkChainLinkNum(&chain)-2), zRandF(-zPI,zPI) );
    cell->data.ref.pos.c.z = 0;
    rkChainIK( &chain, dis, zTOL, 0 );
    zVec3DSub( &cell->data.ref.pos, zFrame3DPos(rkChainLinkWldFrame(&chain,rkChainLinkNum(&chain)-1)), &err );
    if( !zVec3DIsTol( &err, zTOL*10 ) ){
      zVecFPrint( stderr, dis );
      zVec3DFPrint( stderr, &cell->data.ref.pos );
      zVec3DFPrint( stderr, zFrame3DPos(rkChainLinkWldFrame(&chain,rkChainLinkNum(&chain)-1)) );
      eprintf( "error\n" );
      zVec3DFPrint( stderr, &err );
      result = false;
    }
  }
  rkChainDestroy( &chain );
  zVecFree( dis );
  zAssert( rkChainIK (revolute joint), result );
}

void assert_ik_spher(void)
{
  rkChain chain;
  rkIKAttr attr;
  zVec dis;
  zVec3D err1, err2;
  rkIKCell *ca0, *ca1;
  const int n = 100;
  int i;
  bool result = true;

  rkChainInit( &chain );
  rkLinkArrayAlloc( rkChainLinkArray(&chain), 3 );
  /* link #0 */
  chain_create_link( &chain, 0, &rk_joint_fixed );
  zMat3DCreate( rkChainLinkOrgAtt(&chain,0), 1, 0, 0, 0, 0, 1, 0,-1, 0 );
  zFrame3DCopy( rkChainLinkOrgFrame(&chain,0), rkChainLinkAdjFrame(&chain,0) );
  /* link #1 */
  chain_create_link( &chain, 1, &rk_joint_spher );
  zFrame3DCopy( rkChainLinkOrgFrame(&chain,1), rkChainLinkAdjFrame(&chain,1) );
  rkLinkAddChild( rkChainLink(&chain,0), rkChainLink(&chain,1) );
  /* link #2 */
  chain_create_link( &chain, 2, &rk_joint_spher );
  zFrame3DCopy( rkChainLinkOrgFrame(&chain,2), rkChainLinkAdjFrame(&chain,2) );
  rkLinkAddChild( rkChainLink(&chain,1), rkChainLink(&chain,2) );

  rkChainSetMass( &chain, 1.0 ); /* dummy weight */
  rkChainSetJointIDOffset( &chain );
  rkChainUpdateFK( &chain );
  rkChainUpdateID( &chain );

  dis = zVecAlloc( rkChainJointSize(&chain) );
  rkChainGetJointDisAll( &chain, dis );
  rkChainRegisterIKJointID( &chain, 1, 0.01 );
  rkChainRegisterIKJointID( &chain, 2, 0.00001 );

  attr.id = 1;
  ca0 = rkChainRegisterIKCellWldAtt( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  attr.id = 2;
  ca1 = rkChainRegisterIKCellWldAtt( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  for( i=0; i<n; i++ ){
    rkIKCellSetRef( ca0, zRandF(-zPI,zPI), zRandF(-zPI,zPI), zRandF(-zPI,zPI) );
    rkIKCellSetRef( ca1, zRandF(-zPI,zPI), zRandF(-zPI,zPI), zRandF(-zPI,zPI) );
    rkChainIK( &chain, dis, zTOL, 0 );
    zMat3DError( &ca0->data.ref.att, rkChainLinkWldAtt(&chain,1), &err1 );
    zMat3DError( &ca1->data.ref.att, rkChainLinkWldAtt(&chain,2), &err2 );
    if( !zVec3DIsTol( &err1, zTOL*10 ) && zVec3DIsTol( &err2, zTOL*10 ) ){
      eprintf( "error\n" );
      zVec3DFPrint( stderr, &err1 );
      zVec3DFPrint( stderr, &err2 );
      result = false;
    }
  }
  rkChainDestroy( &chain );
  zVecFree( dis );
  zAssert( rkChainIK (spherical joint), result );
}

void assert_ik_float(void)
{
  rkChain chain;
  rkIKAttr attr;
  zVec dis;
  zVec6D err1, err2;
  rkIKCell *cl0, *ca0, *cl1, *ca1;
  const int n = 100;
  int i;
  bool result = true;

  rkChainInit( &chain );
  rkLinkArrayAlloc( rkChainLinkArray(&chain), 3 );
  /* link #0 */
  chain_create_link( &chain, 0, &rk_joint_fixed );
  zMat3DCreate( rkChainLinkOrgAtt(&chain,0), 1, 0, 0, 0, 0, 1, 0,-1, 0 );
  zFrame3DCopy( rkChainLinkOrgFrame(&chain,0), rkChainLinkAdjFrame(&chain,0) );
  /* link #1 */
  chain_create_link( &chain, 1, &rk_joint_float );
  zFrame3DCopy( rkChainLinkOrgFrame(&chain,1), rkChainLinkAdjFrame(&chain,1) );
  rkLinkAddChild( rkChainLink(&chain,0), rkChainLink(&chain,1) );
  /* link #2 */
  chain_create_link( &chain, 2, &rk_joint_float );
  zFrame3DCopy( rkChainLinkOrgFrame(&chain,2), rkChainLinkAdjFrame(&chain,2) );
  rkLinkAddChild( rkChainLink(&chain,1), rkChainLink(&chain,2) );

  rkChainSetMass( &chain, 1.0 ); /* dummy weight */
  rkChainSetJointIDOffset( &chain );
  rkChainUpdateFK( &chain );
  rkChainUpdateID( &chain );

  dis = zVecAlloc( rkChainJointSize(&chain) );
  rkChainGetJointDisAll( &chain, dis );
  rkChainRegisterIKJointID( &chain, 1, 0.001 );
  rkChainRegisterIKJointID( &chain, 2, 0.001 );

  attr.id = 1;
  cl0 = rkChainRegisterIKCellWldPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  ca0 = rkChainRegisterIKCellWldAtt( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  attr.id = 2;
  cl1 = rkChainRegisterIKCellWldPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  ca1 = rkChainRegisterIKCellWldAtt( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  for( i=0; i<n;i ++ ){
    rkIKCellSetRef( cl0, zRandF(-10,10), zRandF(-10,10), zRandF(-10,10) );
    rkIKCellSetRef( ca0, zRandF(-zPI,zPI), zRandF(-zPI,zPI), zRandF(-zPI,zPI) );
    rkIKCellSetRef( cl1, zRandF(-10,10), zRandF(-10,10), zRandF(-10,10) );
    rkIKCellSetRef( ca1, zRandF(-zPI,zPI), zRandF(-zPI,zPI), zRandF(-zPI,zPI) );
    rkChainIK( &chain, dis, zTOL, 0 );
    zVec3DSub( &cl0->data.ref.pos, rkChainLinkWldPos(&chain,1), zVec6DLin(&err1) );
    zMat3DError( &ca0->data.ref.att, rkChainLinkWldAtt(&chain,1), zVec6DAng(&err1) );
    zVec3DSub( &cl1->data.ref.pos, rkChainLinkWldPos(&chain,2), zVec6DLin(&err2) );
    zMat3DError( &ca1->data.ref.att, rkChainLinkWldAtt(&chain,2), zVec6DAng(&err2) );
    if( !zVec6DIsTol( &err1, zTOL*10 ) && zVec6DIsTol( &err2, zTOL*10 ) ){
      eprintf( "error\n" );
      zVec6DFPrint( stderr, &err1 );
      zVec6DFPrint( stderr, &err2 );
      result = false;
    }
  }
  rkChainDestroy( &chain );
  zVecFree( dis );
  zAssert( rkChainIK (float joint), result );
}

void assert_ik_l2l(void)
{
  rkChain chain;
  rkIKAttr attr;
  zVec dis;
  zVec3D err;
  zMat3D rl;
  rkIKCell *cell[4];
  const int nl = 5, n = 100;
  int i;
  bool result = true;

  rkChainInit( &chain );
  rkLinkArrayAlloc( rkChainLinkArray(&chain), nl*2+1 );
  chain_create_link( &chain, 0, &rk_joint_fixed );
  chain_add_link( &chain, 1, 0, &rk_joint_spher );
  chain_add_link( &chain, nl+1, 0, &rk_joint_spher );
  for( i=1; i<nl-1; i++ ){
    chain_add_link( &chain, i+1, i, &rk_joint_spher );
    chain_add_link( &chain, nl+i+1, nl+i, &rk_joint_spher );
  }
  chain_add_link( &chain, nl, nl-1, &rk_joint_spher );
  chain_add_link( &chain, nl*2, nl*2-1, &rk_joint_spher );

  rkChainSetMass( &chain, 1.0 ); /* dummy weight */
  rkChainSetJointIDOffset( &chain );

  rkChainUpdateFK( &chain );
  rkChainUpdateID( &chain );
  dis = zVecAlloc( rkChainJointSize(&chain) );
  rkChainGetJointDisAll( &chain, dis );
  rkChainRegisterIKJointAll( &chain, 1.0e-7 );

  attr.id = nl;
  cell[0] = rkChainRegisterIKCellWldPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  cell[1] = rkChainRegisterIKCellWldAtt( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  attr.id = nl*2;
  attr.id_sub = nl;
  cell[2] = rkChainRegisterIKCellL2LPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID | RK_IK_ATTR_MASK_ID_SUB );
  cell[3] = rkChainRegisterIKCellL2LAtt( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID | RK_IK_ATTR_MASK_ID_SUB );

  for( i=0; i<n; i++ ){
    zVec3DCreatePolar( &cell[0]->data.ref.pos, zRandF(0,nl-2), zRandF(-zPI,zPI), zRandF(-zPI,zPI) );
    rkIKCellSetRef( cell[1], zRandF(-zPI,zPI), zRandF(-zPI,zPI), zRandF(-zPI,zPI) );
    rkIKCellSetRef( cell[2], 0, 0, 0 );
    rkIKCellSetRef( cell[3], 0, 0, 0 );
    rkChainIK( &chain, dis, zTOL, 0 );

    zVec3DSub( &cell[0]->data.ref.pos, rkChainLinkWldPos(&chain,nl), &err );
    if( !zVec3DIsTol( &err, zTOL*10 ) ){
      eprintf( "world position error\n" );
      zVec3DFPrint( stderr, &err );
      result = false;
    }
    zMat3DError( &cell[1]->data.ref.att, rkChainLinkWldAtt(&chain,nl), &err );
    if( !zVec3DIsTol( &err, zTOL*10 ) ){
      eprintf( "world attitude error\n" );
      zVec3DFPrint( stderr, &err );
      result = false;
    }

    zVec3DSub( rkChainLinkWldPos(&chain,nl), rkChainLinkWldPos(&chain,nl*2), &err );
    zVec3DSubDRC( &err, &cell[2]->data.ref.pos );
    if( !zVec3DIsTol( &err, zTOL*10 ) ){
      eprintf( "relative position error\n" );
      zVec3DFPrint( stderr, &err );
      result = false;
    }
    zMulMat3DTMat3D( rkChainLinkWldAtt(&chain,nl*2), rkChainLinkWldAtt(&chain,nl), &rl );
    zMat3DError( &cell[3]->data.ref.att, &rl, &err );
    if( !zVec3DIsTol( &err, zTOL*10 ) ){
      eprintf( "relative attitude error\n" );
      zVec3DFPrint( stderr, &err );
      result = false;
    }
  }
  rkChainDestroy( &chain );
  zVecFree( dis );
  zAssert( rkChainIK (link-to-link), result );
}

void assert_ik_arm(void)
{
  rkChain chain;
  zVec dis;
  zVec3D err;
  rkIKCell *cell;
  rkIKAttr attr;
  const int n = 100;
  int i;
  bool result = true;

  rkChainReadZTK( &chain, "../example/model/arm.ztk" );
  rkChainRegisterIKJointAll( &chain, 1.0e-7 );
  attr.id = 5;
  cell = rkChainRegisterIKCellWldPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  dis = zVecAlloc( rkChainJointSize( &chain ) );
  for( i=0; i<n; i++ ){
    zVecRandUniform( dis, -zPI, zPI );
    rkChainSetJointDisAll( &chain, dis );
    rkChainUpdateFK( &chain );
    rkIKCellSetRefVec( cell, rkChainLinkWldPos(&chain,attr.id) );
    rkChainNeutralize( &chain );
    rkChainIK( &chain, dis, zTOL, 0 );
    zVec3DSub( rkIKCellRefPos(cell), rkChainLinkWldPos(&chain,attr.id), &err );
    if( !zVec3DIsTiny( &err ) ){
      eprintf( "error\n" );
      zVec3DFPrint( stderr, &err );
      result = false;
    }
  }
  rkChainDestroy( &chain );
  zVecFree( dis );
  zAssert( rkChainIK (5-link arm), result );
}

void assert_ik_componentwise(void)
{
  rkChain chain;
  zVec dis;
  rkIKCell *cell;
  rkIKAttr attr;
  double r;
  zAxis axis;
  const int n = 100;
  int i;
  bool result = true, result_eval = true;

  rkChainReadZTK( &chain, "../example/model/arm.ztk" );
  dis = zVecAlloc( rkChainJointSize( &chain ) );
  rkChainRegisterIKJointAll( &chain, 1.0e-7 );
  attr.id = 5;
  r = rkChainLinkWldPos(&chain,attr.id)->c.z - rkChainLinkWldPos(&chain,1)->c.z;
  cell = rkChainRegisterIKCellWldPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  for( i=0; i<n; i++ ){
    axis = zRandI(zX,zY);
    cell->data.ref.pos.e[axis] = r * zRandF(0.1,0.9);
    rkIKCellSetActiveComponent( cell, 0x1 << axis );
    rkChainIK( &chain, dis, zTOL, 0 );
    if( !zIsTol( cell->data.ref.pos.e[axis] - rkChainLinkWldPos(&chain,attr.id)->e[axis], zTOL*10 ) ){
      eprintf( "error(%s) = %.10g\n", zAxisStr(axis), cell->data.ref.pos.e[axis] - rkChainLinkWldPos(&chain,attr.id)->e[axis] );
      result = false;
    }
    /* the residual of inactive components must not be counted. */
    if( !zIsTol( chain._ik->_eval, zTOL*10 ) ) result_eval = false;
  }
  rkChainDestroy( &chain );
  zVecFree( dis );
  zAssert( rkChainIK (componentwise test), result );
  zAssert( rkChainIK (componentwise test, evaluation), result_eval );
}

void assert_ik_iteration(void)
{
  rkChain chain;
  zVec dis;
  rkIKCell *cell;
  rkIKAttr attr;
  const int iter = 2;
  int count_unconverged, count_converged;

  rkChainReadZTK( &chain, "../example/model/arm.ztk" );
  dis = zVecAlloc( rkChainJointSize( &chain ) );
  rkChainRegisterIKJointAll( &chain, 1.0e-7 );
  attr.id = 5;
  cell = rkChainRegisterIKCellWldPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  zVecSetAll( dis, zDeg2Rad(30) );
  rkChainSetJointDisAll( &chain, dis );
  rkChainUpdateFK( &chain );
  rkIKCellSetRefVec( cell, rkChainLinkWldPos(&chain,attr.id) );
  rkChainNeutralize( &chain );
  count_unconverged = rkChainIK( &chain, dis, zTOL, iter );
  count_converged = rkChainIK( &chain, dis, zTOL, 0 );
  rkChainDestroy( &chain );
  zVecFree( dis );
  zAssert( rkChainIK (number of iterations), count_unconverged == iter && count_converged > 0 && count_converged < ZM_MAX_ITER_NUM );
}

bool assert_ik_puma_one(rkChain *chain, rkIKCell *cell[], int id, zVec dis, zVec6D *err)
{
  const double tol = 1.0e-3;

  rkChainIK( chain, dis, zTOL, 0 );
  zMat3DError( rkIKCellRefAtt(cell[0]), rkChainLinkWldAtt(chain,id), zVec6DAng(err) );
  zVec3DSub( rkIKCellRefPos(cell[1]), rkChainLinkWldPos(chain,id), zVec6DLin(err) );
  return zVec6DIsTol( err, tol );
}

void assert_ik_puma(void)
{
  rkChain chain;
  zVec dis;
  zVec6D err;
  rkIKCell *cell[2];
  rkIKAttr attr;
  const int n = 100;
  const int retry_max = 5; /* maximum number of retries for one reference */
  const int stall_max = 1; /* maximum number of references that need retries */
  int i, j, stall_count = 0;
  bool result = true;

  rkChainReadZTK( &chain, "../example/model/puma.ztk" );
  rkChainRegisterIKJointAll( &chain, 1.0e-7 );
  attr.id = 6;
  cell[0] = rkChainRegisterIKCellWldAtt( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  cell[1] = rkChainRegisterIKCellWldPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  dis = zVecAlloc( rkChainJointSize( &chain ) );
  for( i=0; i<n; i++ ){
    zVecRandUniform( dis, -zPI, zPI );
    rkChainSetJointDisAll( &chain, dis );
    rkChainUpdateFK( &chain );
    rkIKCellSetRefAtt( cell[0], rkChainLinkWldAtt(&chain,attr.id) );
    rkIKCellSetRefVec( cell[1], rkChainLinkWldPos(&chain,attr.id) );
    rkChainNeutralize( &chain );
    if( assert_ik_puma_one( &chain, cell, attr.id, dis, &err ) ) continue;
    /* The solver rarely (about once in 30,000 references) stalls near a singular posture where the
       remaining error is out of the range space of Jacobian matrix. Retry from random postures. */
    if( ++stall_count > stall_max ) result = false;
    for( j=0; j<retry_max; j++ ){
      zVecRandUniform( dis, -zPI, zPI );
      rkChainSetJointDisAll( &chain, dis );
      rkChainUpdateFK( &chain );
      if( assert_ik_puma_one( &chain, cell, attr.id, dis, &err ) ) break;
    }
    if( j == retry_max ){
      zVec6DPrint( &err );
      result = false;
    }
  }
  rkChainDestroy( &chain );
  zVecFree( dis );
  zAssert( rkChainIK (PUMA), result );
}

bool assert_ik_rjo_test(rkChain *chain, rkIKCell *entry[], zVec q, double px, double py, double pz, double ax, double ay, double az)
{
  zVec6D ref, err;
  zFrame3D fd;

  zVec6DCreate( &ref, px, py, pz, ax, ay, az );
  zVec6DToFrame3DZYX( &ref, &fd );
  rkIKCellSetRefVec( entry[0], zVec6DLin(&ref) );
  rkIKCellSetRefVec( entry[1], zVec6DAng(&ref) );
  rkChainIK_RJO( chain, q, zTOL, 0 );
  zFrame3DError( &fd, rkChainLinkWldFrame(chain,rkIKCellAttr(entry[0])->id), &err );
  return zVec6DIsTiny( &err );
}

void assert_ik_rjo(void)
{
  rkChain chain;
  rkIKAttr attr;
  rkIKCell *entry[2];
  zVec q;
  const double wn = 1.0e-7;
  bool result = true;

  rkChainReadZTK( &chain, "../example/model/H5.ztk" );
  rkChainRegisterIKJoint( &chain, "left_hip_rotation",    wn );
  rkChainRegisterIKJoint( &chain, "left_hip_abduction",   wn );
  rkChainRegisterIKJoint( &chain, "left_hip_flexion",     wn );
  rkChainRegisterIKJoint( &chain, "left_knee_flexion",    wn );
  rkChainRegisterIKJoint( &chain, "left_ankle_flexion",   wn );
  rkChainRegisterIKJoint( &chain, "left_ankle_abduction", wn );
  zVec3DZero( &attr.attention_point );
  rkIKAttrSetLinkID( &attr, &chain, "left_foot" );
  entry[0] = rkChainRegisterIKCellWldPos( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID | RK_IK_ATTR_MASK_ATTENTION_POINT );
  entry[1] = rkChainRegisterIKCellWldAtt( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  q = zVecAlloc( zArraySize( rkChainIKJointIndex(&chain) ) );
  if( !assert_ik_rjo_test( &chain, entry, q, 0.01,-0.02, 0.05, 0, 0, 0 ) ) result = false;
  if( !assert_ik_rjo_test( &chain, entry, q, 0.1,  0.2,  0.2,  0, 0, 0 ) ) result = false;
  if( !assert_ik_rjo_test( &chain, entry, q, 0.01,-0.02, 0.05,-0.25*zPI, 0, 0 ) ) result = false;
  if( !assert_ik_rjo_test( &chain, entry, q, 0.01,-0.02, 0.05, 0.25*zPI, 0, 0 ) ) result = false;
  if( !assert_ik_rjo_test( &chain, entry, q, 0.01,-0.02, 0.05, 0,-0.25*zPI, 0 ) ) result = false;
  if( !assert_ik_rjo_test( &chain, entry, q, 0.01,-0.02, 0.05, 0, 0.25*zPI, 0 ) ) result = false;
  if( !assert_ik_rjo_test( &chain, entry, q, 0.01,-0.02, 0.05, 0, 0,-0.25*zPI ) ) result = false;
  if( !assert_ik_rjo_test( &chain, entry, q, 0.01,-0.02, 0.05, 0, 0, 0.25*zPI ) ) result = false;

  rkChainDestroy( &chain );
  zVecFree( q );
  zAssert( rkChainIK_RJO (H5), result );
}

/* the solution has to be found beyond the ends of the movable range of a revolute joint. */
void assert_ik_joint_range(void)
{
  const double range[][2] = { { -90, 270 }, { 0, 360 }, { -180, 180 }, { 0, 720 }, { -720, 90 } };
  const int nr = 5, n = 100;
  rkChain chain;
  rkIKCell *cell;
  rkIKAttr attr;
  zVec dis;
  zVec3D err;
  double dmin, dmax;
  int i, j, k;
  bool result = true;

  rkChainInit( &chain );
  rkLinkArrayAlloc( rkChainLinkArray(&chain), 1 );
  chain_create_link( &chain, 0, &rk_joint_revol );
  rkChainSetMass( &chain, 1.0 ); /* dummy weight */
  rkChainSetJointIDOffset( &chain );
  dis = zVecAlloc( rkChainJointSize(&chain) );
  rkChainRegisterIKJointAll( &chain, 0.01 );
  attr.id = 0;
  cell = rkChainRegisterIKCellWldAtt( &chain, NULL, 0, &attr, RK_IK_ATTR_MASK_ID );
  for( i=0; i<nr; i++ ){
    dmin = zDeg2Rad( range[i][0] );
    dmax = zDeg2Rad( range[i][1] );
    rkJointSetMin( rkChainLinkJoint(&chain,0), &dmin );
    rkJointSetMax( rkChainLinkJoint(&chain,0), &dmax );
    for( j=0; j<n; j++ )
      for( k=0; k<2; k++ ){
        zMat3DFromZYX( rkIKCellRefAtt(cell), zRandF(dmin,dmax), 0, 0 );
        zVecSetElem( dis, 0, zRandF(dmin,dmax) );
        rkChainSetJointDisAll( &chain, dis );
        rkChainUpdateFK( &chain );
        if( k == 0 )
          rkChainIK( &chain, dis, zTOL, 0 );
        else
          rkChainIK_RJO( &chain, dis, zTOL, 0 );
        zMat3DError( rkIKCellRefAtt(cell), rkChainLinkWldAtt(&chain,0), &err );
        if( !zVec3DIsTol( &err, 1.0e-6 ) || zVecElem(dis,0) < dmin || zVecElem(dis,0) > dmax ){
          eprintf( "range = [%g, %g], displacement = %g, error = %g\n", range[i][0], range[i][1], zRad2Deg(zVecElem(dis,0)), zVec3DNorm(&err) );
          result = false;
        }
      }
  }
  rkChainDestroy( &chain );
  zVecFree( dis );
  zAssert( rkChainIK (movable range of a revolute joint), result );
}

int main(void)
{
  zRandInit();
  assert_ik_find_constraint();
  assert_ik_register_joint();
  assert_ik_register_cell();
  assert_ik_register_cell_dup();
  assert_ik_find_cell();
  assert_ik_set_priority();
  assert_ik_revol();
  assert_ik_spher();
  assert_ik_float();
  assert_ik_l2l();
  assert_ik_arm();
  assert_ik_componentwise();
  assert_ik_iteration();
  assert_ik_puma();
  assert_ik_rjo();
  assert_ik_joint_range();
  return 0;
}
