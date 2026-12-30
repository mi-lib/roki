/* RoKi - Robot Kinetics library
 * Copyright (C) 1998 Tomomichi Sugihara (Zhidao)
 *
 * rk_chain - kinematic chain, kinematics and dynamics
 */

#include <roki/rk_chain.h>

/* initialize a kinematic chain. */
void rkChainInit(rkChain *chain)
{
  zNameSetPtr( chain, NULL );
  zArrayInit( rkChainLinkArray(chain) );
  rkChainSetShape( chain, NULL );
  zArrayInit( rkChainMotorSpecArray(chain) );
  rkChainSetWldCOM( chain, ZVEC3DZERO );
  rkChainSetCOMVel( chain, ZVEC3DZERO );
  rkChainSetCOMAcc( chain, ZVEC3DZERO );
  chain->_ik = NULL;
  chain->_fdequation = NULL;
}

/* destroy a kinematic chain. */
void rkChainDestroy(rkChain *chain)
{
  if( !chain ) return;
  zNameFree( chain );
  rkLinkArrayDestroy( rkChainLinkArray(chain) );
  zMultiShape3DDestroy( rkChainShape(chain) );
  zFree( rkChainShape(chain) );
  rkMotorSpecArrayDestroy( rkChainMotorSpecArray(chain) );
  rkChainDestroyIK( chain );
  rkChainFreeFDEquation( chain );
  rkChainInit( chain );
}

/* clone a kinematic chain. */
rkChain *rkChainClone(rkChain *org, rkChain *cln)
{
  char name[BUFSIZ];

  if( !cln || !org ){
    ZRUNERROR( RK_WARN_CHAIN_NULL );
    return NULL;
  }
  if( rkChainLinkNum(org) == 0 ){
    ZRUNERROR( RK_WARN_CHAIN_EMPTY );
    return NULL;
  }
  rkChainInit( cln );
  sprintf( name, "%s_clone", zName(org) );
  if( !zNameSet( cln, name ) ){
    ZALLOCERROR();
    return NULL;
  }
  if( rkChainShape(org) && !( rkChainShape(cln) = zMultiShape3DClone( rkChainShape(org) ) ) )
    return NULL;
  if( !rkMotorSpecArrayClone( rkChainMotorSpecArray(org), rkChainMotorSpecArray(cln) ) )
    return NULL;
  if( !rkLinkArrayClone( rkChainLinkArray(org), rkChainLinkArray(cln), rkChainShape(org), rkChainShape(cln), rkChainMotorSpecArray(org), rkChainMotorSpecArray(cln) ) )
    return NULL;
  rkChainCopyState( org, cln );
  if( !rkChainCloneIK( org, cln ) )
    return NULL;
  return cln;
}

/* copy state of a kinematic chain. */
rkChain *rkChainCopyState(rkChain *src, rkChain *dest)
{
  int i;

  for( i=0; i<rkChainLinkNum(src); i++ )
    rkLinkCopyState( rkChainLink(src,i), rkChainLink(dest,i) );
  zVec3DCopy( rkChainWldCOM(src), rkChainWldCOM(dest) );
  zVec3DCopy( rkChainCOMVel(src), rkChainCOMVel(dest) );
  zVec3DCopy( rkChainCOMAcc(src), rkChainCOMAcc(dest) );
  return dest;
}

/* count the total number of joint of a kinematic chain. */
int rkChainJointSize(rkChain *chain)
{
  int i, size;

  for( size=0, i=0; i<rkChainLinkNum(chain); i++ )
    size += rkChainLinkJointDOF(chain,i);
  return size;
}

/* create default joint index of a kinematic chain. */
zIndex rkChainCreateDefaultJointIndex(rkChain *chain)
{
  int i, count;
  zIndex index;

  for( count=0, i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointDOF(chain,i) > 0 ) count++;
  if( !( index = zIndexCreate( count ) ) ){
    ZALLOCERROR();
    return NULL;
  }
  for( count=0, i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointDOF(chain,i) > 0 ){
      zIndexSetElemNC( index, count, i );
      count++;
    }
  return index;
}

/* count the total joint size indicated in a kinematic chain. */
int rkChainJointIndexSize(rkChain *chain, zIndex idx)
{
  int i, size;

  for( size=0, i=0; i<zArraySize(idx); i++ )
    size += rkChainLinkJointDOF(chain,zIndexElemNC(idx,i));
  return size;
}

/* find a link of a kinematic chain from name. */
rkLink *rkChainFindLink(rkChain *chain, const char *name)
{
  rkLink *l;

  zArrayFindName( rkChainLinkArray(chain), name, l );
  if( !l ) ZRUNERROR( RK_ERR_LINK_UNKNOWN, name );
  return l;
}

/* find a link identifier of a kinematic chain from name. */
int rkChainFindLinkID(rkChain *chain, const char *name)
{
  rkLink *l;
  return ( l = rkChainFindLink( chain, name ) ) ? rkChainLinkIDOffset(chain,l) : -1;
}

/* find a joint identifier offset of a link of a kinematic chain from name. */
int rkChainFindLinkJointIDOffset(rkChain *chain, const char *name)
{
  rkLink *l;
  return ( l = rkChainFindLink( chain, name ) ) ? rkLinkJointIDOffset(l) : -1;
}

/* check if a link is included in a kinematic chain. */
bool rkChainLinkIsIncluded(rkChain *chain, rkLink *link)
{
  int dp;

  dp = rkChainLinkIDOffset( chain, link );
  return dp >= 0 && dp < rkChainLinkNum(chain);
}

/* set joint displacements of a kinematic chain. */
void rkChainSetJointDis(rkChain *chain, const zIndex index, const zVec dis)
{
  int i;
  double *dp;

  for( dp=zVecBuf(dis), i=0; i<zArraySize(index); i++ ){
    rkChainLinkJointSetDis( chain, zIndexElemNC(index,i), dp );
    dp += rkChainLinkJointDOF(chain,zIndexElemNC(index,i));
  }
}

/* continuously update joint displacements of a kinematic chain. */
void rkChainSetJointDisCNT(rkChain *chain, const zIndex index, const zVec dis, double dt)
{
  int i;
  double *dp;

  for( dp=zVecBuf(dis), i=0; i<zArraySize(index); i++ ){
    rkChainLinkJointSetDisCNT( chain, zIndexElemNC(index,i), dp, dt );
    dp += rkChainLinkJointDOF(chain,zIndexElemNC(index,i));
  }
}

/* set joint velocities of a kinematic chain. */
void rkChainSetJointVel(rkChain *chain, const zIndex index, const zVec vel)
{
  int i;
  double *vp;

  for( vp=zVecBuf(vel), i=0; i<zArraySize(index); i++ ){
    rkJointSetVel( rkChainLinkJoint(chain,zIndexElemNC(index,i)), vp );
    vp += rkChainLinkJointDOF(chain,zIndexElemNC(index,i));
  }
}

/* set joint accelerations of a kinematic chain. */
void rkChainSetJointAcc(rkChain *chain, const zIndex index, const zVec acc)
{
  int i;
  double *vp;

  for( vp=zVecBuf(acc), i=0; i<zArraySize(index); i++ ){
    rkJointSetAcc( rkChainLinkJoint(chain,zIndexElemNC(index,i)), vp );
    vp += rkChainLinkJointDOF(chain,zIndexElemNC(index,i));
  }
}

/* set joint velocities and accelerations of a kinematic chain. */
void rkChainSetJointRate(rkChain *chain, const zIndex index, const zVec vel, const zVec acc)
{
  int i;
  double *vp, *ap;

  for( vp=zVecBuf(vel), ap=zVecBuf(acc), i=0; i<zArraySize(index); i++ ){
    rkJointSetVel( rkChainLinkJoint(chain,zIndexElemNC(index,i)), vp );
    rkJointSetAcc( rkChainLinkJoint(chain,zIndexElemNC(index,i)), ap );
    vp += rkChainLinkJointDOF(chain,zIndexElemNC(index,i));
    ap += rkChainLinkJointDOF(chain,zIndexElemNC(index,i));
  }
}

/* get joint displacements of a kinematic chain. */
zVec rkChainGetJointDis(rkChain *chain, const zIndex index, const zVec dis)
{
  int i;
  double *dp;

  for( dp=zVecBuf(dis), i=0; i<zArraySize(index); i++ ){
    rkChainLinkJointGetDis( chain, zIndexElemNC(index,i), dp );
    dp += rkChainLinkJointDOF(chain,zIndexElemNC(index,i));
  }
  return dis;
}

/* get joint velocities of a kinematic chain. */
zVec rkChainGetJointVel(rkChain *chain, const zIndex index, const zVec vel)
{
  int i;
  double *dp;

  for( dp=zVecBuf(vel), i=0; i<zArraySize(index); i++ ){
    rkChainLinkJointGetVel( chain, zIndexElemNC(index,i), dp );
    dp += rkChainLinkJointDOF(chain,zIndexElemNC(index,i));
  }
  return vel;
}

/* get joint accelerations of a kinematic chain. */
zVec rkChainGetJointAcc(rkChain *chain, const zIndex index, zVec acc)
{
  int i;
  double *dp;

  for( dp=zVecBuf(acc), i=0; i<zArraySize(index); i++ ){
    rkChainLinkJointGetAcc( chain, zIndexElemNC(index,i), dp );
    dp += rkChainLinkJointDOF(chain,zIndexElemNC(index,i));
  }
  return acc;
}

/* set all joint displacements of a kinematic chain. */
void rkChainSetJointDisAll(rkChain *chain, const zVec dis)
{
  int i;

  if( dis ){
    for( i=0; i<rkChainLinkNum(chain); i++ )
      if( rkChainLinkJointIDOffset(chain,i) >= 0 )
        rkChainLinkJointSetDis( chain, i, &zVecElemNC(dis,rkChainLinkJointIDOffset(chain,i)) );
  } else{
    for( i=0; i<rkChainLinkNum(chain); i++ )
      if( rkChainLinkJointIDOffset(chain,i) >= 0 )
        rkChainLinkJointSetDis( chain, i, ZVEC6DZERO->e );
  }
}

/* concatenate all joint displacements of a kinematic chain. */
void rkChainCatJointDisAll(rkChain *chain, zVec dis, double k, const zVec catdis)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 )
      rkJointCatDis( rkChainLinkJoint(chain,i), &zVecElemNC(dis,rkChainLinkJointIDOffset(chain,i)), k, &zVecElemNC(catdis,rkChainLinkJointIDOffset(chain,i)) );
}

/* subtract all joint displacements of a kinematic chain. */
void rkChainSubJointDisAll(rkChain *chain, zVec dis, const zVec subdis)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 )
      rkJointSubDis( rkChainLinkJoint(chain,i), &zVecElemNC(dis,rkChainLinkJointIDOffset(chain,i)), &zVecElemNC(subdis,rkChainLinkJointIDOffset(chain,i)) );
}

/* continuously update all joint displacements of a kinematic chain. */
void rkChainSetJointDisCNTAll(rkChain *chain, const zVec dis, double dt)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 )
      rkChainLinkJointSetDisCNT( chain, i, &zVecElemNC(dis,rkChainLinkJointIDOffset(chain,i)), dt );
}

/* set all joint velocities of a kinematic chain. */
void rkChainSetJointVelAll(rkChain *chain, const zVec vel)
{
  int i;

  if( vel ){
    for( i=0; i<rkChainLinkNum(chain); i++ )
      if( rkChainLinkJointIDOffset(chain,i) >= 0 )
        rkJointSetVel( rkChainLinkJoint(chain,i), &zVecElemNC(vel,rkChainLinkJointIDOffset(chain,i)) );
  } else{
    for( i=0; i<rkChainLinkNum(chain); i++ )
      if( rkChainLinkJointIDOffset(chain,i) >= 0 )
        rkJointSetVel( rkChainLinkJoint(chain,i), ZVEC6DZERO->e );
  }
}

/* set all joint accelerations of a kinematic chain. */
void rkChainSetJointAccAll(rkChain *chain, const zVec acc)
{
  int i;

  if( acc ){
    for( i=0; i<rkChainLinkNum(chain); i++ )
      if( rkChainLinkJointIDOffset(chain,i) >= 0 )
        rkJointSetAcc( rkChainLinkJoint(chain,i), &zVecElemNC(acc,rkChainLinkJointIDOffset(chain,i)) );
  } else{
    for( i=0; i<rkChainLinkNum(chain); i++ )
      if( rkChainLinkJointIDOffset(chain,i) >= 0 )
        rkJointSetAcc( rkChainLinkJoint(chain,i), ZVEC6DZERO->e );
  }
}

/* set all joint velocities and accelerations of a kinematic chain. */
void rkChainSetJointRateAll(rkChain *chain, const zVec vel, const zVec acc)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 ){
      rkJointSetVel( rkChainLinkJoint(chain,i), &zVecElemNC(vel,rkChainLinkJointIDOffset(chain,i)) );
      rkJointSetAcc( rkChainLinkJoint(chain,i), &zVecElemNC(acc,rkChainLinkJointIDOffset(chain,i)) );
    }
}

/* set all joint torques of a kinematic chain. */
void rkChainSetJointTrqAll(rkChain *chain, const zVec trq)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 )
      rkChainLinkJointSetTrq( chain, i, &zVecElemNC(trq,rkChainLinkJointIDOffset(chain,i)) );
}

/* get minimum and maximum displacements of all joints of a kinematic chain. */
void rkChainGetJointLimitAll(rkChain *chain, zVec min, zVec max)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 ){
      rkChainLinkJointGetMin( chain, i, &zVecElemNC(min,rkChainLinkJointIDOffset(chain,i)) );
      rkChainLinkJointGetMax( chain, i, &zVecElemNC(max,rkChainLinkJointIDOffset(chain,i)) );
    }
}

/* get all joint displacements of a kinematic chain. */
zVec rkChainGetJointDisAll(rkChain *chain, zVec dis)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 )
      rkChainLinkJointGetDis( chain, i, &zVecElemNC(dis,rkChainLinkJointIDOffset(chain,i)) );
  return dis;
}

/* get all joint velocities of a kinematic chain. */
zVec rkChainGetJointVelAll(rkChain *chain, zVec vel)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 )
      rkChainLinkJointGetVel( chain, i, &zVecElemNC(vel,rkChainLinkJointIDOffset(chain,i)) );
  return vel;
}

/* get all joint accelerations of a kinematic chain. */
zVec rkChainGetJointAccAll(rkChain *chain, zVec acc)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 )
      rkChainLinkJointGetAcc( chain, i, &zVecElemNC(acc,rkChainLinkJointIDOffset(chain,i)) );
  return acc;
}

/* get all joint torques of a kinematic chain. */
zVec rkChainGetJointTrqAll(rkChain *chain, zVec trq)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 )
      rkChainLinkJointGetTrq( chain, i, &zVecElemNC(trq,rkChainLinkJointIDOffset(chain,i)) );
  return trq;
}

/* set all link configurations of a kinematic chain. */
void rkChainSetConf(rkChain *chain, const zVec conf)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    zArrayToFrame3DAA( &zVecElemNC(conf,i*6), rkChainLinkWldFrame(chain,i) );
  rkLinkConfToJointDis( rkChainRoot(chain) );
}

/* get all link configurations of a kinematic chain. */
zVec rkChainGetConf(rkChain *chain, zVec conf)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    zFrame3DToArrayAA( rkChainLinkWldFrame(chain,i), &zVecElemNC(conf,i*6) );
  return conf;
}

/* set all joint motor trq of a kinematic chain. */
void rkChainSetMotorInputAll(rkChain *chain, const zVec input)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointIDOffset(chain,i) >= 0 )
      rkChainLinkJointMotorSetInput(chain,i,&zVecElemNC(input,rkChainLinkJointIDOffset(chain,i)));
}

/* update link frames of a kinematic chain via forward kinematics. */
void rkChainUpdateFK(rkChain *chain)
{
  rkChainUpdateFrame( chain );
  rkChainUpdateCOM( chain );
}

/* solve forward kinematics of a kinematic chain. */
void rkChainFK(rkChain *chain, const zVec dis)
{
  rkChainSetJointDisAll( chain, dis );
  rkChainUpdateFK( chain );
  /* for closed-loop */
  if( chain->_ik )
    rkChainIK( chain, dis, zTOL, 0 );
}

/* neutralize all joints of a kinematic chain. */
void rkChainNeutralize(rkChain *chain)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    rkChainLinkJointNeutralize( chain, i );
  rkChainUpdateFK( chain );
}

/* update link states and joint torques of a kinematic chain via inverse dynamics. */
void rkChainUpdateID_G(rkChain *chain, const zVec6D *g)
{
  rkChainUpdateRateG( chain, g );
  rkChainUpdateJointWrench( chain );
  rkChainUpdateCOMVel( chain );
  rkChainUpdateCOMAcc( chain );
}

/* solve inverse dynamics of a kinematic chain. */
zVec rkChainID_G(rkChain *chain, const zVec dis, const zVec vel, const zVec acc, const zVec6D *g, zVec trq)
{
  rkChainFK( chain, dis );
  rkChainSetJointRateAll( chain, vel, acc );
  rkChainUpdateID_G( chain, g );
  rkChainGetJointTrqAll( chain, trq );
  return trq;
}

/* continuously update joint displacements of a kinematic chain over a time step. */
void rkChainFKCNT(rkChain *chain, const zVec dis, double dt)
{
  /* TODO: this should be modified for closed-loop kinematic chain. */
  rkChainSetJointDisCNTAll( chain, dis, dt );
  rkChainUpdateFK( chain );
  rkChainUpdateID( chain );
}

/* link acceleration at zero joint acceleration. */
zVec6D *rkChainLinkZeroAccG(rkChain *chain, int id, const zVec3D *p, const zVec6D *g, zVec6D *a0)
{
  zVec3D tmp;

  rkChainSetJointAccAll( chain, NULL );
  rkChainUpdateRateG( chain, g );
  rkChainLinkPointAcc( chain, id, p, &tmp );
  _zMulMat3DVec3D( rkChainLinkWldAtt(chain,id), &tmp, zVec6DLin(a0) );
  _zMulMat3DVec3D( rkChainLinkWldAtt(chain,id), rkChainLinkAngAcc(chain,id), zVec6DAng(a0) );
  return a0;
}

/* the center of mass of a kinematic chain with respect to the total/world frame. */
zVec3D *rkChainUpdateCOM(rkChain *chain)
{
  int i;

  rkChainSetWldCOM( chain, ZVEC3DZERO );
  for( i=0; i<rkChainLinkNum(chain); i++ )
    zVec3DCatDRC( rkChainWldCOM(chain), rkChainLinkMass(chain,i), rkChainLinkWldCOM(chain,i) );
  return zVec3DDivDRC( rkChainWldCOM(chain), rkChainMass(chain) );
}

/* velocity of the center of mass of a kinematic chain with respect to the world frame. */
zVec3D *rkChainUpdateCOMVel(rkChain *chain)
{
  int i;
  zVec3D v;

  rkChainSetCOMVel( chain, ZVEC3DZERO );
  for( i=0; i<rkChainLinkNum(chain); i++ ){
    /* COM velocity of link is with respect to the local frame,
       while COM velocity of a kinematic chain is with respect to
       the world frame. */
    zMulMat3DVec3D( rkChainLinkWldAtt(chain,i), rkChainLinkCOMVel(chain,i), &v );
    zVec3DCatDRC( rkChainCOMVel(chain), rkChainLinkMass(chain,i)/rkChainMass(chain), &v );
  }
  return rkChainCOMVel(chain);
}

/* acceleration of the center of mass of a kinematic chain with respect to the world frame. */
zVec3D *rkChainUpdateCOMAcc(rkChain *chain)
{
  int i;
  zVec3D a;

  rkChainSetCOMAcc( chain, ZVEC3DZERO );
  for( i=0; i<rkChainLinkNum(chain); i++ ){
    /* COM acceleration of a link is with respect to the local frame,
       while COM acceleration of a kinematic chain is with respect to
       the world frame. */
    zMulMat3DVec3D( rkChainLinkWldAtt(chain,i), rkChainLinkCOMAcc(chain,i), &a );
    zVec3DCatDRC( rkChainCOMAcc(chain), rkChainLinkMass(chain,i)/rkChainMass(chain), &a );
  }
  return rkChainCOMAcc(chain);
}

/* Zero Moment Point of a kinematic chain. */
zVec3D *rkChainZMP(rkChain *chain, double z, zVec3D *zmp)
{
  zVec3D dz;
  double f;

  rkChainGravityDir( chain, &dz );
  if( zIsTiny( ( f = zVec3DInnerProd( &dz, rkChainRootForce(chain) ) ) ) )
    return NULL; /* ZMP does not exist (floating). */
  zVec3DOuterProd( &dz, rkChainRootTorque(chain), zmp );
  zVec3DCatDRC( zmp, z - rkChainRootPos(chain)->c.z, rkChainRootForce(chain) );
  zVec3DDivDRC( zmp, f );
  return zXform3DDRC( rkChainRootFrame(chain), zmp );
}

/* net torque around vertical axis exerted to a kinematic chain. */
double rkChainYawTorque(rkChain *chain)
{
  zVec3D dz;

  rkChainGravityDir( chain, &dz );
  return zVec3DInnerProd(rkChainRootTorque(chain),rkChainRootForce(chain)) / zVec3DInnerProd(rkChainRootTorque(chain),&dz);
}

/* linear momentum of a kinematic chain. */
zVec3D *rkChainLinearMomentum(const rkChain *chain, zVec3D *momentum)
{
  int i;
  zVec3D tmp;

  zVec3DZero( momentum );
  for( i=0; i<rkChainLinkNum(chain); i++ ){
    rkLinkLinearMomentum( rkChainLink(chain,i), &tmp );
    _zMulMat3DVec3DDRC( rkChainLinkWldAtt(chain,i), &tmp );
    _zVec3DAddDRC( momentum, &tmp );
  }
  return momentum;
}

/* angular momentum of a kinematic chain. */
zVec3D *rkChainAngularMomentum(const rkChain *chain, const zVec3D *p, zVec3D *am)
{
  int i;
  zVec3D tp, tmp;

  zVec3DZero( am );
  for( i=0; i<rkChainLinkNum(chain); i++ ){
    zXform3DInv( rkChainLinkWldFrame(chain,i), p, &tp );
    rkLinkAngularMomentum( rkChainLink(chain,i), &tp, &tmp );
    zMulMat3DVec3DDRC( rkChainLinkWldAtt(chain,i), &tmp );
    zVec3DAddDRC( am, &tmp );
  }
  return am;
}

/* recursively computes linear momentum of a kinematic chain. */
zVec3D *rkChainLinearMomentumRecursive(const rkChain *chain, zVec3D *momentum)
{
  zVec3D tmp;

  rkLinkLinearMomentumRecursive( rkChainRoot(chain), &tmp );
  _zMulMat3DVec3D( rkChainRootAtt(chain), &tmp, momentum );
  return momentum;
}

/* recursively computes angular momentum of a kinematic chain. */
zVec3D *rkChainAngularMomentumRecursive(const rkChain *chain, const zVec3D *pos, zVec3D *am)
{
  zVec3D tmp;

  rkLinkAngularMomentumRecursive( rkChainRoot(chain), pos, &tmp );
  _zMulMat3DVec3D( rkChainRootAtt(chain), &tmp, am );
  return am;
}

/* kinetic energy of a kinematic chain. */
double rkChainKineticEnergy(const rkChain *chain)
{
  int i;
  double energy = 0;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    energy += rkLinkKineticEnergy( rkChainLink(chain,i) );
  return energy;
}

/* combine mass properties of a kinematic chain. */
rkMP *rkChainCombineMP(const rkChain *chain, rkMP *mp)
{
  int i;

  rkMPZero( mp );
  for( i=0; i<rkChainLinkNum(chain); i++ )
    rkLinkMergeMP( rkChainLink(chain,i), mp );
  return mp;
}

/* bias force vector of a kinematic chain. */
static void _rkChainBiasVec(rkChain *chain, zVec bias, const zVec6D *g)
{
  rkChainSetJointAccAll( chain, NULL );
  rkChainUpdateID_G( chain, g );
  rkChainGetJointTrqAll( chain, bias );
}

/* bias force vector of a kinematic chain by the unit vector method. */
zVec rkChainBiasVecG(rkChain *chain, zVec bias, const zVec6D *g)
{
  if( zVecSizeNC(bias) != rkChainJointSize(chain) ){
    ZRUNERROR( RK_ERR_CHAIN_MISMATCH_MAT_VEC_SIZES );
    return NULL;
  }
  _rkChainBiasVec( chain, bias, g );
  return bias;
}

/* inertia matrix of a kinematic chain from momentum Jacobian matrices. */
zMat rkChainInertiaMatMJ(rkChain *chain, zMat inertia)
{
  zMat jacobi, inertia_tmp, tmp;
  zMatStruct mp;
  zMat3D mpe;
  int i, n;

  n = rkChainJointSize( chain );
  if( !zMatIsSqr( inertia ) || zMatRowSizeNC(inertia) != n ){
    ZRUNERROR( RK_ERR_CHAIN_MISMATCH_MAT_VEC_SIZES );
    return NULL;
  }
  inertia_tmp = zMatAllocSqr( n );
  jacobi = zMatAlloc( 3, n );
  tmp = zMatAlloc( 3, n );
  zMatAssignArray( &mp, 3, 3, (double *)&mpe );
  zMatZero( inertia );
  for( i=rkChainLinkNum(chain)-1; i>=0; i-- ){
    /* linear component */
    rkChainLinkWldLinJacobi( chain, i, rkChainLinkCOM(chain,i), jacobi );
    zMatMulNC( jacobi, rkChainLinkMass(chain,i), tmp );
    zMulMatTMatNC( jacobi, tmp, inertia_tmp );
    zMatAddNCDRC( inertia, inertia_tmp );
    /* angular component */
    rkChainLinkWldAngJacobi( chain, i, jacobi );
    rkLinkWldInertia( rkChainLink(chain, i), &mpe );
    zMulMatMatNC( &mp, jacobi, tmp );
    zMulMatTMatNC( jacobi, tmp, inertia_tmp );
    zMatAddNCDRC( inertia, inertia_tmp );
  }
  zMatFreeAtOnce( 3, inertia_tmp, jacobi, tmp );
  return inertia;
}

/* inertia matrix of a kinematic chain by the unit vector method. */
/* note: bias is an input and has to be precomputed. */
static void _rkChainInertiaMatUV(rkChain *chain, const zVec bias, zMat inertia)
{
  int i, j;
  int k;
  zVecStruct h;
  double acc[] = { 0, 0, 0, 0, 0, 0 };

  rkChainSetJointAccAll( chain, NULL );
  /* inertia matrix */
  for( i=j=0; j<rkChainLinkNum(chain); j++ )
    for( k=0; k<rkChainLinkJointDOF(chain,j); k++, i++ ){
      zVecAssignArray( &h, zMatRowSizeNC(inertia), zMatRowBufNC( inertia, i ) );
      acc[k] = 1;
      rkChainLinkJointSetAcc( chain, j, acc );
      rkChainUpdateID0G( chain );
      rkChainGetJointTrqAll( chain, &h );
      zVecSubNCDRC( &h, bias );
      acc[k] = 0;
      rkChainLinkJointSetAcc( chain, j, acc );
    }
}

/* inertia matrix of a kinematic chain by the unit vector method. */
zMat rkChainInertiaMatUV(rkChain *chain, zMat inertia)
{
  zVec bias;

  if( !zMatIsSqr( inertia ) || zMatColSizeNC(inertia) != rkChainJointSize(chain) ){
    ZRUNERROR( RK_ERR_CHAIN_MISMATCH_MAT_VEC_SIZES );
    return NULL;
  }
  if( !( bias = zVecAlloc( zMatRowSizeNC(inertia) ) ) ) return NULL;
  _rkChainBiasVec( chain, bias, ZVEC6DZERO );
  _rkChainInertiaMatUV( chain, bias, inertia );
  zVecFree( bias );
  return inertia;
}

/* compute a cell of the inertia matrix of a kinematic chain based on the composite rigid body method. */
static void _rkChainLinkInertiaMatCRB(rkLink *link, zVec6D wi[], zVec6D si[], zMat hij, zMat inertia)
{
  rkLink *lp;
  zFrame3D f;
  int i, j;

  /* diagonal block */
  rkJointCRBWrench( rkLinkJoint(link), rkLinkCRB(link), wi );
  rkJointCRBXform( rkLinkJoint(link), ZFRAME3DIDENT, si );
  zMatSetSizeNC( hij, rkLinkJointDOF(link), rkLinkJointDOF(link) );
  for( i=0; i<rkLinkJointDOF(link); i++ )
    for( j=0; j<rkLinkJointDOF(link); j++ )
      zMatElemNC(hij,i,j) = zVec6DInnerProd( &si[i], &wi[j] );
  zMatPutNC( inertia, rkLinkJointIDOffset(link), rkLinkJointIDOffset(link), hij );
  /* non-diagonal block */
  for( lp=rkLinkParent(link); lp; lp=rkLinkParent(lp) ){
    _zFrame3DXform( rkLinkWldFrame(link), rkLinkWldFrame(lp), &f );
    rkJointCRBXform( rkLinkJoint(lp), &f, si );
    zMatSetSizeNC( hij, rkLinkJointDOF(lp), rkLinkJointDOF(link) );
    for( i=0; i<rkLinkJointDOF(lp); i++ )
      for( j=0; j<rkLinkJointDOF(link); j++ )
        zMatElemNC(hij,i,j) = zVec6DInnerProd( &si[i], &wi[j] );
    zMatPutNC(  inertia, rkLinkJointIDOffset(lp), rkLinkJointIDOffset(link), hij );
    zMatTPutNC( inertia, rkLinkJointIDOffset(link), rkLinkJointIDOffset(lp), hij );
  }

  if( rkLinkChild(link) )
    _rkChainLinkInertiaMatCRB( rkLinkChild(link), wi, si, hij, inertia );
  if( rkLinkSibl(link) )
    _rkChainLinkInertiaMatCRB( rkLinkSibl(link), wi, si, hij, inertia );
}

/* compute the inertia matrix of a kinematic chain based on the composite rigid body method. */
zMat rkChainInertiaMatCRB(rkChain *chain, zMat inertia)
{
  zMatStruct hij;
  zVec6D wi[6], si[6];
  double _e[36];

  rkChainUpdateCRB( chain );
  zMatAssignArray( &hij, 6, 6, _e );
  zMatZero( inertia );
  _rkChainLinkInertiaMatCRB( rkChainRoot(chain), wi, si, &hij, inertia );
  return inertia;
}

zMat (* rkChainInertiaMat)(rkChain*,zMat) = rkChainInertiaMatCRB;

/* inertia matrix and bias force vector of a kinematic chain by the unit vector method. */
bool rkChainInertiaMatBiasVecUV_G(rkChain *chain, zMat inertia, zVec bias, const zVec6D *g)
{
  if( !zMatIsSqr( inertia ) || !zMatColVecSizeEqual( inertia, bias ) ||
      zVecSizeNC(bias) != rkChainJointSize(chain) ){
    ZRUNERROR( RK_ERR_CHAIN_MISMATCH_MAT_VEC_SIZES );
    return false;
  }
  _rkChainBiasVec( chain, bias, g );
  _rkChainInertiaMatUV( chain, bias, inertia );
  return true;
}

/* inertia matrix and bias force vector of a kinematic chain by the composite rigid body method. */
bool rkChainInertiaMatBiasVecCRB_G(rkChain *chain, zMat inertia, zVec bias, const zVec6D *g)
{
  if( !zMatIsSqr( inertia ) || !zMatColVecSizeEqual( inertia, bias ) ||
      zVecSizeNC(bias) != rkChainJointSize(chain) ){
    ZRUNERROR( RK_ERR_CHAIN_MISMATCH_MAT_VEC_SIZES );
    return false;
  }
  _rkChainBiasVec( chain, bias, g );
  rkChainInertiaMatCRB( chain, inertia );
  return true;
}

bool (* rkChainInertiaMatBiasVecG)(rkChain*,zMat,zVec,const zVec6D*) = rkChainInertiaMatBiasVecCRB_G;

/* forward dynamics */

ZDEF_DECLED_STRUCT( __ROKI_CLASS_EXPORT, rkFDEquation ){
  zMat fd_mat;
  zVec fd_vec;
  zVec _le_s;
  zIndex _le_index;
};

/* free workspace for forward dynamics equation */
static void _rkFDEquationFree(rkFDEquation *fdequation)
{
  zMatFree( fdequation->fd_mat );
  zVecFree( fdequation->fd_vec );
  zVecFree( fdequation->_le_s );
  zIndexFree( fdequation->_le_index );
}

/* allocate workspace for forward dynamics equation */
static rkFDEquation *_rkFDEquationAlloc(rkFDEquation *fdequation, rkChain *chain)
{
  int size;

  if( ( size = rkChainJointSize( chain ) ) < 1 ){
    ZRUNWARN( "cannot compute forward dynamics of a zero-DOF kinematic chain" );
    return NULL;
  }
  fdequation->fd_mat = zMatAllocSqr( size );
  fdequation->fd_vec = zVecAlloc( size );
  fdequation->_le_s = zVecAlloc( size );
  fdequation->_le_index = zIndexCreate( size );
  if( !fdequation->fd_mat || !fdequation->fd_vec || !fdequation->_le_s || !fdequation->_le_index ){
    ZALLOCERROR();
    return NULL;
  }
  return fdequation;
}

/* create internal workspace for forward dynamics equation */
rkChain *rkChainAllocFDEquation(rkChain *chain)
{
  if( !( chain->_fdequation = zAlloc( rkFDEquation, 1 ) ) ){
    ZALLOCERROR();
    return NULL;
  }
  if( !_rkFDEquationAlloc( chain->_fdequation, chain ) ){
    rkChainFreeFDEquation( chain );
    return NULL;
  }
  return chain;
}

/* destroy internal workspace for forward dynamics equation */
void rkChainFreeFDEquation(rkChain *chain)
{
  if( !chain->_fdequation ) return;
  _rkFDEquationFree( chain->_fdequation );
  zFree( chain->_fdequation );
}

/* forward dynamics of a kinematic chain by directly solving equation of motion. */
zVec rkChainFD_G(rkChain *chain, const zVec dis, const zVec vel, const zVec trq, const zVec6D *g, zVec acc)
{
  if( !chain->_fdequation )
    if( !rkChainAllocFDEquation( chain ) ) return NULL;
  rkChainFK( chain, dis );
  rkChainSetJointVelAll( chain, vel );
  rkChainInertiaMatBiasVecG( chain, chain->_fdequation->fd_mat, chain->_fdequation->fd_vec, g );
  zVecSub( trq, chain->_fdequation->fd_vec, chain->_fdequation->fd_vec );
  zIndexOrder( chain->_fdequation->_le_index, 0 );
  zLESolveGaussDST( chain->_fdequation->fd_mat, chain->_fdequation->fd_vec, acc,
    chain->_fdequation->_le_index, chain->_fdequation->_le_s );
  return acc;
}

/* set joint identifier offset values of links of a kinematic chain. */
void rkChainSetJointIDOffset(rkChain *chain)
{
  int i, s;

  for( i=0, s=0; i<rkChainLinkNum(chain); i++ )
    if( rkChainLinkJointDOF(chain,i) > 0 ){
      rkLinkSetJointIDOffset( rkChainLink(chain,i), s );
      s += rkChainLinkJointDOF(chain,i);
    } else
      rkLinkSetJointIDOffset( rkChainLink(chain,i), -1 );
}

/* make a set of vertices of a kinematic chain. */
zVec3DData *rkChainVertData(rkChain *chain, zVec3DData *data)
{
  rkLink *l;
  zShape3DListCell *sc;
  zShape3D s;
  zVec3D v;
  int i, j;
  bool result = true;

  zVec3DDataInitList( data );
  for( i=0; i<rkChainLinkNum(chain); i++ ){
    l = rkChainLink(chain,i);
    zListForEach( rkLinkShapeList(l), sc ){
      if( sc->data->com == &zeo_shape3d_ph_com ){
        for( j=0; j<zShape3DVertNum(sc->data); j++ ){
          zXform3D( rkLinkWldFrame(l), zShape3DVert(sc->data,j), &v );
          if( !zVec3DDataAdd( data, &v ) ) goto RKCHAIN_VERT_DATA_ERROR;
        }
      } else{
        zShape3DClone( sc->data, &s, NULL );
        if( !zShape3DToPH( &s ) ){
          result = false;
        } else
        for( j=0; j<zShape3DVertNum(&s); j++ ){
          if( !zVec3DDataAdd( data, zShape3DVert(&s,j) ) ) result = false;
        }
        zShape3DDestroy( &s );
        if( !result ) goto RKCHAIN_VERT_DATA_ERROR;
      }
    }
  }
  return data;

 RKCHAIN_VERT_DATA_ERROR:
  zVec3DDataDestroy( data );
  return NULL;
}

/* generate the bounding ball of a kinematic chain. */
zSphere3D *rkChainBoundingBall(rkChain *chain, zSphere3D *bb)
{
  zVec3DData data;

  if( rkChainVertData( chain, &data ) ){
    zVec3DDataBoundingBall( &data, bb, NULL );
    zVec3DDataDestroy( &data );
  } else
    bb = NULL;
  return bb;
}

/* move a shape to another, and make the original empty. */
static void _rkChainShapeMove(zShape3D *src, zShape3D *dest)
{
  zNameSetPtr( dest, zNamePtr(src) );
  dest->com = src->com;
  dest->body = src->body;
  zShape3DSetOptic( dest, zShape3DOptic(src) );
  zShape3DSetTexture( dest, zShape3DTexture(src) );
  zShape3DInit( src );
}

/* destroy an array of shapes. */
static void _rkChainShapeArrayDestroy(zShape3DArray *array)
{
  int i;

  for( i=0; i<zArraySize(array); i++ )
    zShape3DDestroy( zArrayElemNC(array,i) );
  zArrayFree( array );
}

/* allocate an array of empty shapes. */
static bool _rkChainShapeArrayAlloc(zShape3DArray *array, int num)
{
  int i;

  zArrayAlloc( array, zShape3D, num );
  if( zArraySize(array) != num ) return false;
  for( i=0; i<num; i++ )
    zShape3DInit( zArrayElemNC(array,i) );
  return true;
}

/* allocate lists of shapes for all links of a kinematic chain. */
static zShape3DList *_rkChainShapeListAlloc(const rkChain *chain)
{
  zShape3DList *list;
  int i;

  if( !( list = zAlloc( zShape3DList, zMax(rkChainLinkNum(chain),1) ) ) ){
    ZALLOCERROR();
    return NULL;
  }
  for( i=0; i<rkChainLinkNum(chain); i++ )
    zListInit( &list[i] );
  return list;
}

/* free lists of shapes for all links of a kinematic chain. */
static void _rkChainShapeListFree(const rkChain *chain, zShape3DList *list)
{
  int i;

  if( !list ) return;
  for( i=0; i<rkChainLinkNum(chain); i++ )
    zShape3DListDestroy( &list[i] );
  free( list );
}

/* overwrite shapes of a kinematic chain and the lists of shapes of all links. The original shapes are
 * destroyed, so that those to be kept have to be moved to the new array in advance. */
static void _rkChainShapeOverwrite(rkChain *chain, zShape3DArray *array, zShape3DList *list)
{
  int i;

  for( i=0; i<rkChainLinkNum(chain); i++ ){
    zShape3DListDestroy( rkChainLinkShapeList(chain,i) );
    zListMoveTo( &list[i], rkChainLinkShapeList(chain,i) );
  }
  _rkChainShapeArrayDestroy( zMultiShape3DShapeArray(rkChainShape(chain)) );
  zArrayMoveTo( array, zMultiShape3DShapeArray(rkChainShape(chain)) );
}

/* a function that creates unnamed parts to replace a shape. The array of parts is left empty
 * if the shape is to be left as it is. */
typedef bool (* _rkChainShapePartFunc)(const zShape3D *shape, const double param[], zShape3DArray *part);

/* move parts that replace a shape into an array of shapes from the head-th one. They are named after
 * the original shape with numbers, where names of the other original shapes and of the new shapes so far
 * created are skipped. */
static bool _rkChainShapeMovePart(const zMultiShape3D *ms, const zShape3D *org, zShape3DArray *part, zShape3DArray *array, int head)
{
  zShape3D *shape, *found;
  char *name;
  int count = 0, i;
  bool ret = false;

  if( !( name = zAlloc( char, strlen(zName(org))+16 ) ) ){
    ZALLOCERROR();
    return false;
  }
  strcpy( name, zName(org) );
  for( i=0; i<zArraySize(part); i++ ){
    if( zArraySize(part) > 1 )
      do{
        sprintf( name, "%s_%d", zName(org), count++ );
        if( !( found = zMultiShape3DFindShape( ms, name ) ) )
          zNameFind( zArrayBuf(array), head+i, name, found );
      } while( found );
    shape = zArrayElemNC(array,head+i);
    _rkChainShapeMove( zArrayElemNC(part,i), shape );
    if( !zNameSet( shape, name ) ) goto TERMINATE;
    zShape3DSetOptic( shape, zShape3DOptic(org) );
  }
  ret = true;
 TERMINATE:
  free( name );
  return ret;
}

/* create a list of shapes of a link that refers to an array of new shapes, where the i-th
 * original shape corresponds to the head[i]-th to the (head[i+1]-1)-th ones in the array. */
static bool _rkChainShapeListReplace(const zMultiShape3D *ms, const zShape3DList *org, zShape3DArray *array, const int *head, zShape3DList *list)
{
  zShape3DListCell *cp;
  int i, j;

  zListForEachRew( org, cp ){ /* zShape3DListPush() inserts a shape to the tail. */
    for( i=0; i<zMultiShape3DShapeNum(ms); i++ )
      if( cp->data == zMultiShape3DShape(ms,i) ) break;
    if( i == zMultiShape3DShapeNum(ms) ){ /* a shape out of the chain */
      if( !zShape3DListPush( list, cp->data ) ) return false;
      continue;
    }
    for( j=head[i+1]-1; j>=head[i]; j-- )
      if( !zShape3DListPush( list, zArrayElemNC(array,j) ) ) return false;
  }
  return true;
}

/* replace each shape of a kinematic chain with parts of it. */
static bool _rkChainShapeReplace(rkChain *chain, _rkChainShapePartFunc create_part, const double param[])
{
  zMultiShape3D *ms;
  zShape3DArray array, *part;
  zShape3DList *list = NULL;
  int *head = NULL;
  int i, num;
  bool is_replaced = false, ret = false;

  if( !( ms = rkChainShape(chain) ) || ( num = zMultiShape3DShapeNum(ms) ) <= 0 ) return true;
  zArrayInit( &array );
  if( !( part = zAlloc( zShape3DArray, num ) ) ){
    ZALLOCERROR();
    return false;
  }
  for( i=0; i<num; i++ )
    zArrayInit( &part[i] );
  if( !( head = zAlloc( int, num+1 ) ) ){
    ZALLOCERROR();
    goto TERMINATE;
  }
  for( head[0]=0, i=0; i<num; i++ ){
    if( !create_part( zMultiShape3DShape(ms,i), param, &part[i] ) ) goto TERMINATE;
    if( zArraySize(&part[i]) > 0 ) is_replaced = true;
    head[i+1] = head[i] + zMax( zArraySize(&part[i]), 1 );
  }
  if( !is_replaced ){
    ret = true;
    goto TERMINATE;
  }
  /* The original shapes are not modified until all the new shapes and lists of them are created. */
  if( !_rkChainShapeArrayAlloc( &array, head[num] ) || !( list = _rkChainShapeListAlloc( chain ) ) ) goto TERMINATE;
  for( i=0; i<num; i++ )
    if( zArraySize(&part[i]) > 0 &&
        !_rkChainShapeMovePart( ms, zMultiShape3DShape(ms,i), &part[i], &array, head[i] ) ) goto TERMINATE;
  for( i=0; i<rkChainLinkNum(chain); i++ )
    if( !_rkChainShapeListReplace( ms, rkChainLinkShapeList(chain,i), &array, head, &list[i] ) ) goto TERMINATE;
  for( i=0; i<num; i++ )
    if( zArraySize(&part[i]) == 0 )
      _rkChainShapeMove( zMultiShape3DShape(ms,i), zArrayElemNC(&array,head[i]) );
  _rkChainShapeOverwrite( chain, &array, list );
  ret = true;

 TERMINATE:
  for( i=0; i<num; i++ )
    _rkChainShapeArrayDestroy( &part[i] );
  free( part );
  zFree( head );
  _rkChainShapeListFree( chain, list );
  _rkChainShapeArrayDestroy( &array );
  return ret;
}

/* decompose a shape into convex polyhedra. param[0] is the tolerance of concavity. */
static bool _rkChainShapePartConvexDecomp(const zShape3D *shape, const double param[], zShape3DArray *part)
{
  zPH3DList list;
  zPH3DListCell *cp;
  zShape3D *sp;
  int i = 0;
  bool ret = false;

  if( shape->com != &zeo_shape3d_ph_com || zPH3DIsConvex( zShape3DPH(shape) ) ) return true;
  zListInit( &list );
  if( !zPH3DConvexDecomp( zShape3DPH(shape), &list, param[0] ) ){
    ZRUNWARN( RK_WARN_CHAIN_SHAPE_NOT_DECOMPOSED, zName(shape) );
    zPH3DListDestroy( &list );
    return true;
  }
  if( !_rkChainShapeArrayAlloc( part, zListSize(&list) ) ) goto TERMINATE;
  zListForEach( &list, cp ){
    sp = zArrayElemNC(part,i++);
    if( !( sp->body = ( sp->com = &zeo_shape3d_ph_com )->_clone( &cp->data ) ) ) goto TERMINATE;
  }
  ret = true;
 TERMINATE:
  zPH3DListDestroy( &list );
  return ret;
}

/* decompose non-convex polyhedra of a kinematic chain into convex polyhedra. */
bool rkChainShapeConvexDecomp(rkChain *chain, double tol)
{
  return _rkChainShapeReplace( chain, _rkChainShapePartConvexDecomp, &tol );
}

/* check if a link is fixed to its parent. */
static bool _rkChainLinkIsFixedToParent(const rkLink *link)
{
  return rkLinkParent(link) && rkLinkJoint(link)->com == &rk_joint_fixed;
}

/* add vertices of a shape to a set of vertices with respect to a frame. */
static bool _rkChainShapeAddVert(const zShape3D *shape, const zFrame3D *frame, zVec3DData *data)
{
  zShape3D ph;
  zVec3D v;
  int i;
  bool ret = false;

  zShape3DInit( &ph );
  if( !zShape3DClone( shape, &ph, NULL ) || !zShape3DToPH( &ph ) ) goto TERMINATE;
  for( i=0; i<zShape3DVertNum(&ph); i++ ){
    zXform3D( frame, zShape3DVert(&ph,i), &v );
    if( !zVec3DDataAdd( data, &v ) ) goto TERMINATE;
  }
  ret = true;
 TERMINATE:
  zShape3DDestroy( &ph );
  return ret;
}

/* add vertices of all shapes of a link and its descendants fixed to it to a set of vertices with respect to
 * a frame, and find the first optical information of the shapes. */
static bool _rkChainLinkAddVert(const rkLink *link, const zFrame3D *frame, zVec3DData *data, zOpticalInfo **optic)
{
  zShape3DListCell *cp;
  const rkLink *child;
  zFrame3D child_frame;

  zListForEachRew( rkLinkShapeList(link), cp ){ /* in the order that shapes were pushed */
    if( !*optic ) *optic = zShape3DOptic(cp->data);
    if( !_rkChainShapeAddVert( cp->data, frame, data ) ) return false;
  }
  for( child=rkLinkChild(link); child; child=rkLinkSibl(child) ){
    if( !_rkChainLinkIsFixedToParent( child ) ) continue;
    zFrame3DCascade( frame, rkLinkOrgFrame(child), &child_frame );
    if( !_rkChainLinkAddVert( child, &child_frame, data, optic ) ) return false;
  }
  return true;
}

/* create the convex hull of all shapes of a link and its descendants fixed to it. The shape is left empty
 * if they do not have any shapes. */
static bool _rkChainLinkConvexify(const rkLink *link, zShape3D *shape)
{
  zVec3DData data;
  zOpticalInfo *optic = NULL;
  bool ret = false;

  zVec3DDataInitList( &data );
  if( !_rkChainLinkAddVert( link, ZFRAME3DIDENT, &data, &optic ) ) goto TERMINATE;
  if( zVec3DDataSize(&data) > 0 ){
    if( !zNameSet( shape, zName(link) ) ||
        !( shape->body = ( shape->com = &zeo_shape3d_ph_com )->_alloc() ) ) goto TERMINATE;
    if( !zVec3DDataConvexHull( &data, zShape3DPH(shape) ) ) goto TERMINATE;
    zShape3DSetOptic( shape, optic );
  }
  ret = true;
 TERMINATE:
  zVec3DDataDestroy( &data );
  return ret;
}

/* replace shapes of each link of a kinematic chain with the convex hull of them. */
bool rkChainShapeConvexify(rkChain *chain)
{
  zShape3DArray array;
  zShape3DList *list = NULL;
  int i, num = 0;
  bool ret = false;

  if( !rkChainShape(chain) || rkChainLinkNum(chain) <= 0 ) return true;
  zArrayInit( &array );
  /* The original shapes are not modified until all the convex hulls and lists of them are created. */
  if( !_rkChainShapeArrayAlloc( &array, rkChainLinkNum(chain) ) || !( list = _rkChainShapeListAlloc( chain ) ) ) goto TERMINATE;
  for( i=0; i<rkChainLinkNum(chain); i++ ){
    if( _rkChainLinkIsFixedToParent( rkChainLink(chain,i) ) ) continue;
    if( !_rkChainLinkConvexify( rkChainLink(chain,i), zArrayElemNC(&array,num) ) ) goto TERMINATE;
    if( !zArrayElemNC(&array,num)->body ) continue;
    if( !zShape3DListPush( &list[i], zArrayElemNC(&array,num) ) ) goto TERMINATE;
    num++;
  }
  zArraySetSize( &array, num );
  _rkChainShapeOverwrite( chain, &array, list );
  ret = true;

 TERMINATE:
  _rkChainShapeListFree( chain, list );
  _rkChainShapeArrayDestroy( &array );
  return ret;
}

/* add the bounding ball of a shape to a list of spheres. */
static bool _rkChainShapeAddBoundingBall(const zShape3D *shape, zSphere3DList *list)
{
  zVec3DData data;
  zSphere3D ball;
  bool ret;

  zVec3DDataInitList( &data );
  zSphere3DInit( &ball );
  ret = _rkChainShapeAddVert( shape, ZFRAME3DIDENT, &data ) &&
        zVec3DDataBoundingBall( &data, &ball, NULL ) > 0 && zSphere3DListAdd( list, &ball );
  zVec3DDataDestroy( &data );
  return ret;
}

/* fill a shape with spheres. param[0] and param[1] are the ratio of the volume to be filled and the
 * tolerance of spheres to stick out, respectively. */
static bool _rkChainShapePartFillSphere(const zShape3D *shape, const double param[], zShape3DArray *part)
{
  zSphere3DList list;
  zSphere3DListCell *cp;
  int i = 0;
  bool ret = false;

  if( shape->com == &zeo_shape3d_sphere_com ) return true;
  if( zShape3DFillSphere( shape, param[0], param[1], &list ) == 0 ){
    ZRUNWARN( RK_WARN_CHAIN_SHAPE_NOT_FILLED, zName(shape) );
    if( !_rkChainShapeAddBoundingBall( shape, &list ) ) goto TERMINATE;
  }
  if( !_rkChainShapeArrayAlloc( part, zListSize(&list) ) ) goto TERMINATE;
  zListForEach( &list, cp ){
    if( !zShape3DSphereCreate( zArrayElemNC(part,i), zSphere3DCenter(&cp->data), zSphere3DRadius(&cp->data), zSphere3DDiv(&cp->data) ) ) goto TERMINATE;
    i++;
  }
  ret = true;
 TERMINATE:
  zSphere3DListDestroy( &list );
  return ret;
}

/* replace all shapes of a kinematic chain with spheres. */
bool rkChainShapeFillSphere(rkChain *chain, double fillratio, double tol)
{
  double param[2];

  if( !( fillratio > 0 && fillratio <= 1 ) ){
    ZRUNERROR( RK_ERR_CHAIN_SHAPE_INVALID_FILLRATIO, fillratio );
    return false;
  }
  param[0] = fillratio;
  param[1] = tol;
  return _rkChainShapeReplace( chain, _rkChainShapePartFillSphere, param );
}

/* ZTK */

static void *_rkChainNameFromZTK(void *obj, int i, void *arg, ZTK *ztk){
  return zNameSet( (rkChain*)obj, ZTKVal(ztk) ) ? obj : NULL;
}

static bool _rkChainNameFPrintZTK(FILE *fp, int i, const void *obj){
  fprintf( fp, "%s\n", zName((rkChain*)obj) );
  return true;
}

static const ZTKPrp __ztk_prp_rkchain_chain[] = {
  { ZTK_KEY_ROKI_CHAIN_NAME, 1, _rkChainNameFromZTK, _rkChainNameFPrintZTK },
};

static void *_rkChainChainFromZTK(void *obj, int i, void *arg, ZTK *ztk){
  return _ZTKEvalKey( obj, arg, ztk, __ztk_prp_rkchain_chain );
}
static void *_rkChainMotorSpecFromZTK(void *obj, int i, void *arg, ZTK *ztk){
  return rkMotorSpecFromZTK( zArrayElemNC(rkChainMotorSpecArray((rkChain*)obj),i), ztk );
}
static void *_rkChainLinkFromZTK(void *obj, int i, void *arg, ZTK *ztk){
  return rkLinkFromZTK( rkChainLink((rkChain*)obj,i),
    rkChainLinkArray((rkChain*)obj),
    rkChainShape((rkChain*)obj) ? zMultiShape3DShapeArray( rkChainShape((rkChain*)obj) ) : NULL,
    rkChainMotorSpecArray((rkChain*)obj), ztk ) ? obj : NULL;
}
static void *_rkChainLinkConnectFromZTK(void *obj, int i, void *arg, ZTK *ztk){
  return rkLinkConnectFromZTK( rkChainLink((rkChain*)obj,i),
    rkChainLinkArray((rkChain*)obj), ztk ) ? obj : NULL;
}

static bool _rkChainChainFPrintZTK(FILE *fp, int i, const void *obj){
  _ZTKPrpKeyFPrint( fp, obj, __ztk_prp_rkchain_chain );
  return true;
}

static void *_rkChainInitPosFromZTK(void *obj, int i, void *arg, ZTK *ztk){
  zVec3DFromZTK( rkChainOrgPos((rkChain*)obj), ztk );
  return obj;
}
static void *_rkChainInitAttFromZTK(void *obj, int i, void *arg, ZTK *ztk){
  zMat3DFromZTK( rkChainOrgAtt((rkChain*)obj), ztk );
  return obj;
}
static void *_rkChainInitFrameFromZTK(void *obj, int i, void *arg, ZTK *ztk){
  zFrame3DFromZTK( rkChainOrgFrame((rkChain*)obj), ztk );
  return obj;
}
static void *_rkChainInitJointFromZTK(void *obj, int i, void *arg, ZTK *ztk){
  rkLink *link;
  if( !( link = rkChainFindLink( (rkChain*)obj, ZTKVal(ztk) ) ) ){
    ZRUNERROR( RK_ERR_LINK_UNKNOWN, ZTKVal(ztk) );
    return NULL;
  }
  ZTKValNext( ztk );
  rkLinkJoint(link)->com->_dis_fromZTK( rkLinkJoint(link), 0, NULL, ztk );
  return obj;
}

static bool _rkChainInitPosFPrintZTK(FILE *fp, int i, const void *obj){
  zVec3DFPrint( fp, rkChainOrgPos((rkChain*)obj) );
  return true;
}
static bool _rkChainInitAttFPrintZTK(FILE *fp, int i, const void *obj){
  zMat3DFPrint( fp, rkChainOrgAtt((rkChain*)obj) );
  return true;
}

static const ZTKPrp __ztk_prp_rkchain_initkey[] = {
  { ZTK_KEY_ROKI_CHAIN_INIT_POS,    1, _rkChainInitPosFromZTK, _rkChainInitPosFPrintZTK },
  { ZTK_KEY_ROKI_CHAIN_INIT_ATT,    1, _rkChainInitAttFromZTK, _rkChainInitAttFPrintZTK },
  { ZTK_KEY_ROKI_CHAIN_INIT_FRAME,  1, _rkChainInitFrameFromZTK, NULL },
  { ZTK_KEY_ROKI_CHAIN_INIT_JOINT, -1, _rkChainInitJointFromZTK, NULL },
};

static void *_rkChainInitFromZTK(void *obj, int i, void *arg, ZTK *ztk)
{
  if( !_ZTKEvalKey( obj, NULL, ztk, __ztk_prp_rkchain_initkey ) ) return NULL;
  return obj;
}

static bool _rkChainInitFPrintZTK(FILE *fp, int i, const void *obj)
{
  int k;
  rkLink *link;

  if( rkChainLinkNum((rkChain*)obj) > 0 )
    _ZTKPrpKeyFPrint( fp, obj, __ztk_prp_rkchain_initkey );
  for( k=0; k<rkChainLinkNum((rkChain*)obj); k++ ){
    link = rkChainLink((rkChain*)obj,k);
    if( rkLinkJointDOF(link) == 0 || rkJointIsNeutral( rkLinkJoint(link) ) ) continue;
    fprintf( fp, "%s: %s ", ZTK_KEY_ROKI_CHAIN_INIT_JOINT, zName(link) );
    rkJointDisFPrintZTK( fp, rkLinkJoint(link) );
  }
  return true;
}

static const ZTKPrp __ztk_prp_tag_roki_chain_motor[] = {
  { ZTK_TAG_ROKI_MOTOR, -1, _rkChainMotorSpecFromZTK, NULL },
};

static const ZTKPrp __ztk_prp_tag_roki_chain_link[] = {
  { ZTK_TAG_ROKI_LINK, -1, _rkChainLinkFromZTK, NULL },
};

static const ZTKPrp __ztk_prp_tag_roki_chain_connection[] = {
  { ZTK_TAG_ROKI_LINK, -1, _rkChainLinkConnectFromZTK, NULL },
};

static const ZTKPrp __ztk_prp_tag_roki_chain[] = {
  { ZTK_TAG_ROKI_CHAIN, 1, _rkChainChainFromZTK, _rkChainChainFPrintZTK },
  { ZTK_TAG_ROKI_CHAIN_INIT, 1, _rkChainInitFromZTK, NULL },
};

rkChain *rkChainFromZTK(rkChain *chain, ZTK *ztk)
{
  int num_motor, num_link, i;

  rkChainInit( chain );
  /* optical infos and shapes */
  if( ZTKCountTag( ztk, ZTK_TAG_ZEO_SHAPE ) > 0 ){
    if( !( rkChainShape(chain) = zAlloc( zMultiShape3D, 1 ) ) ){
      ZALLOCERROR();
      return NULL;
    }
    if( !zMultiShape3DFromZTK( rkChainShape(chain), ztk ) ) return NULL;
  }
  /* motors */
  if( ( num_motor = ZTKCountTag( ztk, ZTK_TAG_ROKI_MOTOR ) ) > 0 )
    if( !rkMotorSpecArrayAlloc( rkChainMotorSpecArray(chain), num_motor ) ) return NULL;
  /* links */
  if( ( num_link = ZTKCountTag( ztk, ZTK_TAG_ROKI_LINK ) ) > 0 ){
    if( !rkLinkArrayAlloc( rkChainLinkArray(chain), num_link ) ) return NULL;
    _ZTKEvalTag( chain, NULL, ztk, __ztk_prp_tag_roki_chain_motor );
    _ZTKEvalTag( chain, NULL, ztk, __ztk_prp_tag_roki_chain_link );
    _ZTKEvalTag( chain, NULL, ztk, __ztk_prp_tag_roki_chain_connection );
    _ZTKEvalTag( chain, NULL, ztk, __ztk_prp_tag_roki_chain );
    rkChainSetJointIDOffset( chain ); /* joint identifier offset value */
    rkChainUpdateCRBMass( chain );
  } else{
    if( !rkChainShape(chain) ){
      ZRUNWARN( RK_WARN_CHAIN_EMPTY );
      return NULL;
    }
    ZRUNWARN( RK_WARN_CHAIN_SHAPE_ONLY );
    if( !rkLinkArrayAlloc( rkChainLinkArray(chain), 1 ) ) return NULL;
    rkLinkInit( rkChainRoot(chain) );
    if( !rkJointAssignByStr(rkLinkJoint(rkChainRoot(chain)), rk_joint_float.typestr ) ) return NULL;
    for( i=0; i<zMultiShape3DShapeNum(rkChainShape(chain)); i++ )
      rkLinkShapePush( rkChainRoot(chain), zMultiShape3DShape(rkChainShape(chain),i) );
  }
  if( rkChainMass(chain) == 0 )
    rkChainSetMass( chain, 1.0 ); /* dummy weight */
  rkChainUpdateFK( chain );
  rkChainUpdateID( chain );
  rkChainCreateClosure( chain );
  return chain;
}

/* print information of a kinematic chain out to the current position of a file. */
void rkChainFPrintZTK(FILE *fp, const rkChain *chain)
{
  _ZTKPrpTagFPrint( fp, chain, __ztk_prp_tag_roki_chain );
  fprintf( fp, "\n" );
  if( rkChainShape(chain) )
    zMultiShape3DFPrintZTK( fp, rkChainShape(chain) );
  if( zArraySize(rkChainMotorSpecArray(chain)) > 0 )
    rkMotorSpecArrayFPrintZTK( fp, rkChainMotorSpecArray(chain) );
  if( rkChainLinkNum(chain) > 0 ){
    rkLinkArrayFPrintZTK( fp, rkChainLinkArray(chain) );
    fprintf( fp, "[%s]\n", ZTK_TAG_ROKI_CHAIN_INIT );
    _rkChainInitFPrintZTK( fp, 0, chain );
  }
}

/* read a ZTK file and create a new kinematic chain. */
rkChain *rkChainReadZTK(rkChain *chain, const char *filename)
{
  ZTK ztk;

  ZTKInit( &ztk );
  chain = ZTKParse( &ztk, filename ) ? rkChainFromZTK( chain, &ztk ) : NULL;
  ZTKDestroy( &ztk );
  return chain;
}

/* write information of a kinematic chain to a file in ZTK format. */
bool rkChainWriteZTK(const rkChain *chain, const char *filename)
{
  FILE *fp;

  if( !( fp = zOpenZTKFile( filename, "wb" ) ) ) return false;
  rkChainFPrintZTK( fp, chain );
  fclose( fp );
  return true;
}

/* read a ZTK or URDF file and create a new kinematic chain. */
rkChain *rkChainReadFile(rkChain *chain, const char *filename)
{
  char *suffix, suffix_lower[BUFSIZ];

  if( !( suffix = zGetSuffix( filename ) ) ){
    ZRUNERROR( RK_ERR_CHAIN_UNKNOWN_FILETYPE, filename );
    return NULL;
  }
  zStrToLower( suffix, BUFSIZ, suffix_lower );
  if( strcmp( suffix_lower, ZEDA_ZTK_SUFFIX ) == 0 ){
    chain = rkChainReadZTK( chain, filename );
  } else
#if defined( __ZEDA_USE_LIBXML ) && defined( __ROKI_USE_URDF )
  if( strcmp( suffix_lower, RK_URDF_SUFFIX ) == 0 ){
    chain = rkChainReadURDF( chain, filename );
  } else
#endif
    chain = NULL;
  return chain;
}

static const ZTKPrp __ztk_prp_tag_roki_chain_init[] = {
  { ZTK_TAG_ROKI_CHAIN_INIT, 1, _rkChainInitFromZTK, _rkChainInitFPrintZTK },
};

rkChain *rkChainInitFromZTK(rkChain *chain, ZTK *ztk)
{
  _ZTKEvalTag( chain, NULL, ztk, __ztk_prp_tag_roki_chain_init );
  rkChainUpdateFK( chain );
  rkChainUpdateID( chain );
  return chain;
}

void rkChainInitFPrintZTK(FILE *fp, const rkChain *chain)
{
  _ZTKPrpTagFPrint( fp, chain, __ztk_prp_tag_roki_chain_init );
  fprintf( fp, "\n" );
}

rkChain *rkChainInitReadZTK(rkChain *chain, const char *filename)
{
  ZTK ztk;

  ZTKInit( &ztk );
  ZTKParse( &ztk, (char *)filename );
  chain = rkChainInitFromZTK( chain, &ztk );
  ZTKDestroy( &ztk );
  return chain;
}

bool rkChainInitWriteZTK(const rkChain *chain, const char *filename)
{
  FILE *fp;

  if( !( fp = zOpenZTKFile( (char *)filename, "wb" ) ) ) return false;
  rkChainInitFPrintZTK( fp, chain );
  fclose( fp );
  return true;
}

/* print current 6D postures of all links of a kinematic chain out to a file. */
void rkChainPostureFPrint(FILE *fp, const rkChain *chain)
{
  int i;

  fprintf( fp, "chain: %s\n", zName(chain) );
  for( i=0; i<rkChainLinkNum(chain); i++ )
    rkLinkPostureFPrint( fp, rkChainLink(chain,i) );
}

/* print connectivity of a kinematic chain out to a file. */
void rkChainConnectivityFPrint(FILE *fp, const rkChain *chain)
{
  fprintf( fp, "chain: %s\n", zName(chain) );
  rkLinkConnectivityFPrint( fp, rkChainRoot(chain), rkChainRoot(chain), 0, 0 );
}
