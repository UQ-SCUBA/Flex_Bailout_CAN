/**
 * @file bailout_standby_service.h
 * @brief Consensus-thread entry point for bailout standby.
 */
#ifndef BAILOUT_STANDBY_SERVICE_H
#define BAILOUT_STANDBY_SERVICE_H

#include "oxygen_cell_types.h"

/**
 * @brief Run one standby pass. Call from the consensus thread only.
 *
 * @param cells     The CELL_MAX_COUNT cell messages just voted on
 * @param consensus The result of that vote
 */
void bailout_standby_run(const OxygenCellMsg_t *cells,
                         const ConsensusMsg_t *consensus);

#endif /* BAILOUT_STANDBY_SERVICE_H */
